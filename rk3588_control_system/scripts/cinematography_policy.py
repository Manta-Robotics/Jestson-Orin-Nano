"""Board cinema actor. One local JSON line per camera frame, one response per line."""
from __future__ import annotations

import time

_BOOT_NS = time.monotonic_ns()

import argparse
import base64
import hashlib
import io
import json
import math
import select
from pathlib import Path
import sys

_IMAGE_NS = time.monotonic_ns()
import numpy as np
from PIL import Image, ImageFilter
_TORCH_NS = time.monotonic_ns()
import torch
_IMPORTED_NS = time.monotonic_ns()

MODEL_DIR = Path(__file__).resolve().parents[1] / "models" / "cinematography"
SIZE = (320, 180)
# The board's CPU environment has Pillow 9.0.1, before the Resampling enum.
BILINEAR = getattr(Image, "Resampling", Image).BILINEAR
MODES = ("move", "relative_hold", "world_hold")
PERIOD_MS = 500
WINDOW_MS = 120_000
MAX_FRAME_GAP_MS = 600
MAX_LINE_BYTES = 6 * 1024 * 1024


def person_map(target):
    """Represent the one measured detector box; each interior pixel has its YOLO score."""
    probabilities = np.zeros(SIZE[::-1], dtype=np.float32)
    if target is None:
        return probabilities
    if not isinstance(target, dict):
        raise ValueError("Expected one normalized swimmer box")
    x1, y1, x2, y2, confidence = [target[key] for key in ("x1", "y1", "x2", "y2", "confidence")]
    if (not all(type(v) in (float, int) and math.isfinite(v) for v in (x1, y1, x2, y2, confidence))
            or not 0 <= x1 < x2 <= 1 or not 0 <= y1 < y2 <= 1 or not 0 <= confidence <= 1):
        raise ValueError("Invalid normalized swimmer box or confidence")
    w, h = SIZE
    probabilities[math.floor(y1 * h):math.ceil(y2 * h), math.floor(x1 * w):math.ceil(x2 * w)] = confidence
    return probabilities


def prepare_frame(image, probabilities):
    # Pillow convert("RGB") copies an entire HD frame even when it is already RGB.
    resized = (image if image.mode == "RGB" else image.convert("RGB")).resize(SIZE, BILINEAR)
    rgb = np.asarray(resized)
    blurred = np.asarray(resized.filter(ImageFilter.GaussianBlur(2.0)))
    # The training contract uses Sobel on normalized, blurred RGB luminance.
    # Keep the training reference's float32 accumulation order on ARM as
    # well as x86. A BLAS dot product may fuse or reorder these additions.
    # Work in a single contiguous plane. Separate ufunc calls preserve
    # the original float32 product and addition order (no fused multiply-add).
    gray = blurred[..., 0] * np.float32(0.2126)
    gray += blurred[..., 1] * np.float32(0.7152)
    gray += blurred[..., 2] * np.float32(0.0722)
    gray /= np.float32(255.0)
    p = np.pad(gray, 1, mode="edge")
    gx = (p[:-2, 2:] - p[:-2, :-2]) + 2*(p[1:-1, 2:] - p[1:-1, :-2]) + (p[2:, 2:] - p[2:, :-2])
    gy = (p[2:, :-2] - p[:-2, :-2]) + 2*(p[2:, 1:-1] - p[:-2, 1:-1]) + (p[2:, 2:] - p[:-2, 2:])
    # Write the five planes into the final contiguous HWC buffer. Each
    # queued observation owns its storage until its decision is complete.
    channels = np.empty((*gray.shape, 5), dtype=np.float32)
    for axis in range(3):
        np.divide(rgb[..., axis], np.float32(255.0), dtype=np.float32, out=channels[..., axis])
    channels[..., 3] = np.clip(np.hypot(gx, gy) / np.sqrt(32.0), 0, 1)
    channels[..., 4] = probabilities
    return channels


class CudaImagePrep:
    """Per-worker scratch space. Each frame owns its output, including across slots."""

    def __init__(self, device):
        import ctypes as ct
        self.device = device
        self.lib = ct.CDLL(str(Path(__file__).resolve().with_name("cinema_preprocess_1080.so")))
        size = self.lib.manta_workspace_bytes
        size.argtypes = []
        size.restype = ct.c_size_t
        self.run = self.lib.manta_prepare_1080
        self.run.argtypes = [ct.c_void_p, ct.c_size_t] * 4 + [ct.c_void_p]
        self.run.restype = ct.c_int
        n = size()
        if n != 8_236_800:
            raise OSError("Unexpected CUDA image workspace ABI")
        self.buffer = torch.empty(n, dtype=torch.uint8, device=device)

    def __call__(self, image, probabilities):
        if image.mode != "RGB" or image.size != (1920, 1080):
            return prepare_frame(image, probabilities)
        source = np.asarray(image, order="C")
        if (source.dtype != np.uint8 or source.shape != (1080, 1920, 3)
                or not source.flags.c_contiguous or probabilities.dtype != np.float32
                or probabilities.shape != (180, 320) or not probabilities.flags.c_contiguous):
            raise ValueError("Unexpected U57 image layout")
        with torch.cuda.device(self.buffer.device):
            frame = torch.empty((180, 320, 5), device=self.buffer.device, dtype=torch.float32)
            stream = torch.cuda.current_stream(self.buffer.device)
            error = self.run(source.ctypes.data, source.nbytes,
                             probabilities.ctypes.data, probabilities.nbytes,
                             self.buffer.data_ptr(), self.buffer.numel(),
                             frame.data_ptr(), frame.numel() * frame.element_size(),
                             stream.cuda_stream)
        if error:
            # No silent retry after execution starts. Let the normal fault
            # handler invalidate the session rather than reuse old imagery.
            raise RuntimeError(f"CUDA image processing failed ({error})")
        return frame


def image_processor(actor, preference, runtime):
    runtime["imageBackend"] = "cpu"
    if actor.device.type != "cuda" or preference == "cpu":
        return prepare_frame
    try:
        op = CudaImagePrep(actor.device)
    except (OSError, AttributeError, torch.cuda.OutOfMemoryError) as exc:
        runtime["imageFallback"] = f"{type(exc).__name__}: {exc}"[:240]
        return prepare_frame
    runtime["imageBackend"] = "cuda_rgb_1920x1080"
    runtime["imageWorkspaceBytes"] = op.buffer.numel()
    return op



class CinemaActor:
    def __init__(self, model_dir=MODEL_DIR, device="cpu", mark=lambda stage: None):
        mark("fileRead")
        manifest = json.loads((model_dir / "manifest.json").read_text())
        archive = (model_dir / "actor.pt").read_bytes()
        mark("verify")
        if (manifest["schema"] != "manta.onboard.cinema.actor.v1"
                or hashlib.sha256(archive).hexdigest() != manifest["actorSha256"]):
            raise ValueError("Cinema actor archive mismatch")
        self.version = manifest["policyVersion"]
        if device == "cuda":
            mark("cudaInit")
            torch.cuda.init()  # Same worker and device, only after the archive passed verification.
        mark("deserialize")
        self.net = torch.jit.load(io.BytesIO(archive), map_location=device).eval()
        mark("stateInit")
        self.device = torch.device(device)
        self.intent_id = -1
        self.reset_window()

    def reset_window(self):
        self.hidden = torch.zeros(1, 1, 128, device=self.device)
        self.action = self.net.action_mid.clone()
        self.mode = None
        self.decisions = 0
        self.latent = torch.zeros(4, device=self.device)
        self.innovation = torch.zeros(2, device=self.device)

    @torch.inference_mode()
    def decide(self, samples, elapsed_ms):
        if all(isinstance(sample, np.ndarray) for sample in samples):
            frames = torch.as_tensor(np.stack(samples), device=self.device)
        else:
            # Keep CUDA observations resident. A change in camera format can
            # introduce a CPU frame within the same time slot.
            frames = torch.stack([torch.as_tensor(sample, device=self.device)
                                  for sample in samples])
        frames = frames.permute(0, 3, 1, 2)
        mode_history = self.action.new_zeros(3)
        if self.mode is not None:
            mode_history[self.mode] = 1
        remaining = self.action.new_tensor([1.0 - elapsed_ms / WINDOW_MS])
        age = self.action.new_tensor([self.decisions * PERIOD_MS / WINDOW_MS])
        mean, logits, gate, self.hidden = self.net(
            frames, self.action, mode_history, remaining, self.hidden, age)
        first = self.mode is None
        gate_dist = None if first else torch.distributions.Categorical(logits=gate)
        reselect = first or int(gate_dist.sample()) == 1
        if reselect:
            mode_dist = torch.distributions.Categorical(logits=logits)
            self.mode = int(mode_dist.sample())
            self.intent_id += 1
            self.decisions = 0
        self.decisions += 1

        location = mean.clone()
        offsets = torch.zeros_like(mean)
        offsets[:2] = self.net.position_log_scale
        if not first:
            location[2:] = mean[2:] + self.net.log_std[2:].exp() * self.net.rho * self.innovation
            offsets[2:] = (1 - self.net.rho.square()).sqrt().log()
        start_axis = 0 if reselect and self.mode == 0 else 2
        latent = torch.zeros_like(mean)
        noise = torch.randn_like(mean[start_axis:])
        latent[start_axis:] = location[start_axis:] + (self.net.log_std[start_axis:] + offsets[start_axis:]).exp() * noise
        if not reselect:
            latent[:2] = self.latent[:2]
        self.action = self.net.action_mid + self.net.action_half * latent.tanh()
        if self.mode != 0:
            self.action[:2] = 0
        self.latent = latent
        self.innovation = (latent[2:] - mean[2:]) / self.net.log_std[2:].exp()
        # Report only sampled heads. Keep the original draw order and a single
        # host readback for the action and the already evaluated probabilities.
        values = [self.action]
        if not first:
            values.append(gate_dist.probs.reshape(-1)[1:2])
        if reselect:
            values.append(mode_dist.probs.reshape(-1))
        radial, tangential, yaw, pitch, *probabilities = torch.cat(values).tolist()
        return dict(mode=MODES[self.mode], intentId=self.intent_id,
                    intentAgeMs=(self.decisions - 1) * PERIOD_MS,
                    reselectProbability=None if first else probabilities[0],
                    modeProbabilities=probabilities[-3:] if reselect else None,
                    event="reselect" if reselect else "continue",
                    radialMps=radial, tangentialMps=tangential, yawDps=yaw, pitchDps=pitch)


class ObservationGap(ValueError):
    """Recoverable timing failure. Never substitute a new timestamp for a stale frame."""


class FrameSession:
    """First new 5 Hz observation drives the first decision; never use a future frame."""

    def __init__(self, actor, process_image=None):
        self.actor = actor
        self.process_image = process_image or prepare_frame
        self.image_backend = None
        self.start_ms = None
        self.last_id = -1
        self.last_ms = None
        self.next_slot = 0
        self.pending = []
        self.enabled = None
        self.pending_id = None
        self.pending_time_ms = None
        self.needs_reset = False

    def _decide(self):
        if not self.pending:
            raise ObservationGap("No fresh camera observation in decision window")
        self.slot_ms = self.next_slot
        self.batch_size = len(self.pending)
        self.actor_start_ms = time.monotonic_ns() / 1e6
        decision = self.actor.decide(self.pending, self.next_slot)
        self.actor_end_ms = time.monotonic_ns() / 1e6
        self.actor_ms = self.actor_end_ms - self.actor_start_ms
        decision["observationFrameId"] = self.pending_id
        decision["observationTimeMs"] = self.pending_time_ms
        self.pending.clear()
        self.next_slot += PERIOD_MS
        return decision

    def flush_due(self, through):
        # Only release an existing batch. No duplicate observations and no
        # synthetic frame time on a late wake-up.
        if (not self.pending or self.next_slot >= WINDOW_MS
                or not self.start_ms + self.next_slot <= through <= self.last_ms + MAX_FRAME_GAP_MS):
            return None
        return dict(type="sample", frameId=self.last_id, timeMs=self.last_ms,
                    flushed=True, decision=self._decide(), policyVersion=self.actor.version)

    def receive_live(self, message, release):
        try:
            return self.receive(message, release=release)
        except ObservationGap as exc:
            # Drain the failed request. Only an explicitly reset, newer frame can
            # clear the latch. No timer or queued frame may revive this window.
            self.pending.clear()
            self.needs_reset = True
            self.last_id, self.last_ms = message["frameId"], message["timeMs"]
            return dict(type="observation_gap", reason=str(exc), frameId=self.last_id,
                        timeMs=self.last_ms, policyVersion=self.actor.version)

    def receive(self, message, *, release=None):
        if message.get("type") != "frame":
            raise ValueError("Expected camera frame")
        frame_id, now, enabled = (message[key] for key in ("frameId", "timeMs", "visualEnabled"))
        if type(frame_id) is not int or frame_id <= self.last_id:
            raise ValueError("Camera frame ID did not advance")
        if type(now) not in (int, float) or not math.isfinite(now) or now < 0:
            raise ValueError("Invalid camera clock")
        reset = message.get("resetWindow", False)
        if type(reset) is not bool:
            raise ValueError("Invalid policy window reset")
        if self.last_ms is not None and now <= self.last_ms:
            raise ValueError("Camera clock discontinuity")  # Regressions are not transient.
        if type(enabled) is not bool or (not enabled and message.get("target") is not None):
            raise ValueError("Unexpected visual observation while detection is disabled")
        reset_batch = (reset or self.start_ms is None or now - self.start_ms >= WINDOW_MS
                       or self.enabled != enabled)
        prep_start = time.monotonic_ns()
        target_map = person_map(message.get("target"))
        with Image.open(io.BytesIO(base64.b64decode(message["jpeg"], validate=True))) as image:
            if image.format != "JPEG" or min(image.size) < 2 or image.width * image.height > 4096 * 2160:
                raise ValueError("Expected a supported JPEG camera frame")
            if (self.needs_reset and not reset) or (self.last_ms is not None and not reset
                    and now - self.last_ms > MAX_FRAME_GAP_MS):
                image.load()  # A malformed image remains fatal even after a delay.
                raise ObservationGap("Window reset required" if self.needs_reset else "Camera clock discontinuity")
            if not reset_batch and now - self.start_ms >= self.next_slot + PERIOD_MS:
                image.load()
                raise ObservationGap("Missed a PPO decision")
            # A later observation cannot participate in an already due slot.
            # Validate the incoming JPEG before dispatching anything. Publish
            # through the same flush channel as the live monotonic timer.
            if (release is not None and not reset_batch and self.pending
                    and self.next_slot < WINDOW_MS
                    and self.next_slot < now - self.start_ms < self.next_slot + PERIOD_MS):
                image.load()
                before_flush = time.monotonic_ns()
                if now <= before_flush / 1e6:
                    due = self.flush_due(now)
                    if due is not None:
                        release(due, "next_frame")
                prep_start += time.monotonic_ns() - before_flush
            channels = self.process_image(image, target_map)
            self.image_backend = "cpu" if isinstance(channels, np.ndarray) else "cuda"
        self.prepare_ms = (time.monotonic_ns() - prep_start) / 1e6

        # A target pause invalidates recurrent state and pending images, but not
        # the monotonic intent ID checked by the vessel executor.
        if reset_batch:
            self.actor.reset_window()
            self.needs_reset = False
            self.pending.clear()
            self.start_ms = now
            self.next_slot = 0
        elapsed = now - self.start_ms
        decision = None
        if elapsed > self.next_slot:
            decision = self._decide()
        self.pending.append(channels)
        self.pending_id = frame_id
        self.pending_time_ms = now
        if len(self.pending) > 8:
            raise ValueError("Expected sampled camera input at 5 Hz")
        if elapsed == self.next_slot:
            decision = self._decide()
        self.last_id, self.last_ms, self.enabled = frame_id, now, enabled
        reply = dict(type="sample", frameId=frame_id, timeMs=now,
                     decision=decision, policyVersion=self.actor.version)
        if self.pending and self.next_slot < WINDOW_MS:
            reply["nextDecisionMs"] = self.start_ms + self.next_slot
        return reply


def emit(message):
    print(json.dumps(message, separators=(",", ":"), allow_nan=False), flush=True)


def memory_kib(device):
    """Best-effort diagnostics. Tegra shares physical memory, so never gate on these."""
    result = {}
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            key, _, raw = line.partition(":")
            if key in {"MemAvailable", "SwapFree", "NvMapMemUsed"}:
                result[key] = int(raw.split()[0])
    except Exception:
        pass
    try:
        # Avoid creating a context on startup or retrying a failed initialization.
        if device == "cuda" and torch.cuda.is_initialized():
            result["allocated"] = torch.cuda.memory_allocated() // 1024
            result["reserved"] = torch.cuda.memory_reserved() // 1024
            result["peak_allocated"] = torch.cuda.max_memory_allocated() // 1024
    except Exception:
        pass  # Preserve the original error even if the CUDA context is invalid.
    return result


def warm_actor(actor, mark=lambda stage: None):
    # Warm preprocessing and the strided batches used by live decisions before
    # accepting timestamped frames. The first real input has a 600 ms gap budget.
    sample = prepare_frame(Image.new("RGB", SIZE), person_map(None))
    devices = [torch.cuda.current_device()] if actor.device.type == "cuda" else []
    with torch.random.fork_rng(devices=devices):
        for count in (1, 2, 3, 4):
            mark(f"warm_batch_{count}")
            actor.decide([sample] * count, 0)
            actor.decide([sample] * count, PERIOD_MS)
    mark("warm_reset")
    actor.intent_id = -1
    actor.reset_window()
    if devices:
        mark("warm_sync")
        torch.cuda.synchronize(actor.device)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=("cpu", "cuda", "auto"), default="auto")
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--image-device", choices=("auto", "cpu"), default="auto",
                        help="Use the CUDA path on supported RGB frames, or force CPU preprocessing")
    parser.add_argument("--seed", type=int, help="Fixed sampling seed for replay verification")
    parser.add_argument("--live-clock", action="store_true",
                        help="Release pending decisions on the host monotonic capture clock")
    args = parser.parse_args()
    timing = {
        "stdlib": (_IMAGE_NS - _BOOT_NS) / 1e6,
        "imageImports": (_TORCH_NS - _IMAGE_NS) / 1e6,
        "torchImport": (_IMPORTED_NS - _TORCH_NS) / 1e6,
    }
    stage_ns = _IMPORTED_NS
    runtime = {"stage": "setup", "device": args.device, "memory_kib": {}, "timingMs": timing,
               "bootMs": _BOOT_NS / 1e6}

    def close_stage():
        nonlocal stage_ns
        stamp = time.monotonic_ns()
        timing[runtime["stage"]] = (stamp - stage_ns) / 1e6
        stage_ns = stamp

    def mark(stage):
        close_stage()
        runtime["stage"] = stage
        runtime["memory_kib"][stage] = memory_kib(runtime["device"])

    try:
        if not 1 <= args.threads <= 16:
            raise ValueError("Invalid CPU thread count")
        torch.set_num_threads(args.threads)
        if args.seed is not None:
            torch.manual_seed(args.seed)
        mark("deviceProbe")
        device = args.device if args.device != "auto" else ("cuda" if torch.cuda.is_available() else "cpu")
        runtime["device"] = device
        mark("load")
        actor = CinemaActor(device=device, mark=mark)
        mark("warm_setup")
        warm_actor(actor, mark)
        mark("imageSetup")
        process_image = image_processor(actor, args.image_device, runtime)
        session = FrameSession(actor, process_image)
        mark("ready")
        timing["total"] = (time.monotonic_ns() - _BOOT_NS) / 1e6
        emit(dict(type="ready", policyVersion=actor.version, device=device, runtime=runtime))
        runtime["memory_kib"] = {}  # The startup profile was already reported.
        def publish(sample, mode):
            if args.live_clock:
                # These times describe host work only. They must never replace
                # the observation's original timestamp or renew a drive command.
                sample["pipeline"] = {
                    "release": mode,
                    "imageBackend": session.image_backend if mode == "frame" else None,
                    "readMs": read_ms if mode == "frame" else None,
                    "readyMs": time.monotonic_ns() / 1e6,
                    "prepareMs": session.prepare_ms if mode == "frame" else None,
                    "actorMs": session.actor_ms if sample.get("decision") else None,
                }
                if sample.get("decision"):
                    sample["pipeline"].update(
                        dueMs=session.start_ms + session.slot_ms,
                        slotMs=session.slot_ms, samples=session.batch_size,
                        actorStartMs=session.actor_start_ms, actorEndMs=session.actor_end_ms)
            emit(sample)

        while True:
            runtime["stage"] = "read"
            line = sys.stdin.buffer.readline(MAX_LINE_BYTES + 1)
            if not line:
                return 0
            if len(line) > MAX_LINE_BYTES:
                raise ValueError("Input camera frame is too large")
            runtime["stage"] = "frame"
            read_ms = time.monotonic_ns() / 1e6
            message = json.loads(line)
            reply = session.receive_live(message, publish) if args.live_clock else session.receive(message)
            if reply["type"] == "observation_gap":
                emit(reply)
                continue
            publish(reply, "frame")
            # One outstanding frame on stdin. Wake up at the 2 Hz policy
            # deadline even when the camera or JS event loop is busy.
            if args.live_clock and "nextDecisionMs" in reply:
                delay = max(0.0, reply["nextDecisionMs"] / 1000 - time.monotonic())
                if not select.select([sys.stdin.buffer], [], [], delay)[0]:
                    runtime["stage"] = "flush"
                    sample = session.flush_due(time.monotonic_ns() / 1e6)
                    if sample is not None:
                        publish(sample, "timer")
    except Exception as exc:
        if "total" not in timing:
            close_stage()
            timing["total"] = (stage_ns - _BOOT_NS) / 1e6
        runtime["memory_kib"]["failure"] = memory_kib(runtime["device"])
        emit(dict(type="error", reason=f"[{runtime['stage']}] {type(exc).__name__}: {exc}", runtime=runtime))
        return 1


if __name__ == "__main__":
    sys.exit(main())
