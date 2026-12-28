"""Protocol-only failure injection. Never import the actual GPU stack or load weights."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import ANY, MagicMock, patch


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        script = Path(__file__).resolve().parents[1] / "scripts" / "cinematography_policy.py"
        spec = importlib.util.spec_from_file_location("_mock_cinema_runtime", script)
        self.policy = importlib.util.module_from_spec(spec)
        self.torch = MagicMock()
        self.torch.inference_mode.return_value = lambda f:f
        with patch.dict(sys.modules, torch=self.torch, numpy=MagicMock(), PIL=MagicMock()):
            spec.loader.exec_module(self.policy)
        self.cuda = self.torch.cuda
        self.cuda.is_initialized.return_value = True
        self.cuda.memory_allocated.return_value = 1024
        self.cuda.memory_reserved.return_value = 4096
        self.cuda.max_memory_allocated.return_value = 2048
        self.policy.prepare_frame = MagicMock()
        self.policy.person_map = MagicMock()
        self.actor = MagicMock(version="fixture", device=SimpleNamespace(type="cuda"))
        self.actor_class = self.policy.CinemaActor
        self.policy.CinemaActor = MagicMock(return_value=self.actor)

    def invoke(self, frames=b""):
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout), patch.object(sys, "argv", ["stub", "--device", "cuda"]), \
                patch.object(sys, "stdin", SimpleNamespace(buffer=io.BytesIO(frames))):
            code = self.policy.main()
        self.policy.CinemaActor.assert_called_once_with(device="cuda", mark=ANY)
        self.torch.jit.load.assert_not_called()
        return code, [json.loads(line) for line in stdout.getvalue().splitlines()]

    def test_archive_verified_before_cuda_and_deserialization(self):
        root=MagicMock()
        blob=b"mock fixture"
        metadata={"schema":"manta.onboard.cinema.actor.v1","policyVersion":"test","actorSha256":"bad"}
        files = root.__truediv__.return_value
        files.read_bytes.return_value=blob
        files.read_text.return_value=json.dumps(metadata)
        with self.assertRaisesRegex(ValueError,"archive mismatch"):
            self.actor_class(root,device="cuda")
        self.cuda.init.assert_not_called()
        self.torch.jit.load.assert_not_called()
        metadata["actorSha256"]=self.policy.hashlib.sha256(blob).hexdigest()
        files.read_text.return_value=json.dumps(metadata)
        stages=[]
        self.actor_class(root,device="cuda", mark=stages.append)
        self.assertEqual(stages,["fileRead","verify","cudaInit","deserialize","stateInit"])
        self.cuda.init.assert_called_once()
        self.torch.jit.load.assert_called_once()

    def test_probability_diagnostics_preserve_gate_and_mode_draw_count(self):
        model=self.actor_class.__new__(self.actor_class)
        model.net=MagicMock(return_value=(MagicMock(),MagicMock(),MagicMock(),MagicMock()))
        model.device="cpu"
        model.intent_id=-1
        model.reset_window()
        categorical=self.torch.distributions.Categorical
        categorical.return_value.sample.side_effect=[2,0,1,0]  # hold, continue, reselect MOVE
        self.torch.cat.return_value.tolist.side_effect=[
            [0,0,1,2,.3,.3,.4],[0,0,1,2,.05],[.1,.2,1,2,.07,.4,.2,.4]]
        first,second,third=[model.decide([None],slot) for slot in (0,500,1000)]
        self.assertEqual(categorical.return_value.sample.call_count,4)
        self.assertEqual([len(c.args[0]) for c in self.torch.cat.call_args_list],[2,2,3])
        self.assertIsNone(first["reselectProbability"])
        self.assertEqual(first["modeProbabilities"],[.3,.3,.4])
        self.assertEqual(second["mode"],"world_hold")
        self.assertEqual(second["intentAgeMs"],500)
        self.assertEqual(second["reselectProbability"],.05)
        self.assertIsNone(second["modeProbabilities"])
        self.assertEqual(third["mode"],"move")
        self.assertEqual(third["intentAgeMs"],0)
        self.assertEqual(third["reselectProbability"],.07)
        self.assertEqual(third["modeProbabilities"],[.4,.2,.4])

    def test_load_error_survives_missing_cuda_context(self):
        self.policy.CinemaActor.side_effect = RuntimeError("OOM fixture")
        self.cuda.is_initialized.return_value = False
        code, (error,) = self.invoke()
        self.assertEqual(code, 1)
        self.assertEqual(error["runtime"]["stage"], "load")
        self.assertIn("OOM fixture", error["reason"])
        self.cuda.memory_allocated.assert_not_called()
        self.actor.decide.assert_not_called()

    def test_warm_batch_is_identified_and_memory_read_failure_does_not_mask_error(self):
        self.actor.decide.side_effect = [None] * 4 + [RuntimeError("OOM fixture")]
        self.cuda.memory_allocated.side_effect = RuntimeError("invalid context")
        code, (error,) = self.invoke()
        self.assertEqual((code, error["type"]), (1, "error"))
        self.assertEqual(error["runtime"]["stage"], "warm_batch_3")
        self.assertIn("OOM fixture", error["reason"])
        self.assertEqual(self.actor.decide.call_count, 5)

    def test_failure_after_ready_does_not_change_warmup_schedule(self):
        code, (ready, error) = self.invoke(b"{}\n")
        self.assertEqual(code, 1)
        self.assertEqual(ready["runtime"]["stage"], "ready")
        timing = ready["runtime"]["timingMs"]
        for phase in ("stdlib", "imageImports", "torchImport", "deviceProbe", "warm_batch_1",
                      "warm_batch_4", "warm_sync", "total"):
            self.assertGreaterEqual(timing[phase], 0)
        self.assertGreaterEqual(timing["total"], sum(v for k,v in timing.items() if k != "total"))
        self.assertEqual(ready["runtime"]["memory_kib"]["ready"]["reserved"], 4)
        self.assertEqual(error["runtime"]["stage"], "frame")
        self.assertEqual(error["runtime"]["memory_kib"]["failure"]["allocated"], 1)
        self.assertEqual([(len(call.args[0]), call.args[1]) for call in self.actor.decide.call_args_list],
                         [(n, t) for n in (1, 2, 3, 4) for t in (0, 500)])
        self.cuda.synchronize.assert_called_once_with(self.actor.device)


    def fixture_frames(self):
        self.policy.Image.open.return_value.__enter__.return_value = MagicMock(
            format="JPEG", size=(2, 2), width=2, height=2)
        self.actor.decide.side_effect = lambda batch, slot: {"slot":slot, "size":len(batch)}
        self.session = self.policy.FrameSession(self.actor)
        self.messages = []
        self.frame(1, 1000)
        self.frame(2, 1400)

    def frame(self, seq, at, **kw):
        return self.session.receive(dict(type="frame", frameId=seq, timeMs=at,
                                        visualEnabled=False, jpeg="", **kw),
                                    release=lambda result, mode:self.messages.append((mode, result)))

    def test_release_due_before_next_preprocess(self):
        self.fixture_frames()
        self.policy.prepare_frame.side_effect = lambda *args: self.assertEqual(len(self.messages), 1)
        reply = self.frame(3, 1501)
        self.assertEqual(reply["nextDecisionMs"], 2000)
        self.assertIsNone(reply["decision"])
        self.assertEqual(len(self.messages), 1)
        mode, row = self.messages[0]
        self.assertEqual((mode, row["flushed"], row["frameId"],row["timeMs"]),
                         ("next_frame",True,2,1400))
        self.assertEqual(row["decision"], dict(slot=500,size=1,observationFrameId=2,observationTimeMs=1400))
        self.assertIsNone(self.session.flush_due(1502))
        next_row = self.session.flush_due(2000)
        self.assertEqual(next_row["decision"]["observationFrameId"],3)
        self.assertEqual(next_row["decision"]["slot"],1000)
        self.assertIsNone(self.session.flush_due(2000))

    def test_slot_boundary_keeps_current_image_and_reset_cancels_old_batch(self):
        self.fixture_frames()
        d = self.frame(3,1500)["decision"]
        self.assertEqual((d["observationFrameId"],d["size"],d["slot"]),(3,2,500))
        self.frame(4,1700)
        d = self.frame(5,2010,resetWindow=True)["decision"]
        self.assertEqual((d["observationFrameId"],d["size"],d["slot"]),(5,1,0))
        self.assertEqual(self.messages,[])

    def test_invalid_frame_or_missing_window_cannot_dispatch(self):
        self.fixture_frames()
        with self.assertRaisesRegex(ValueError,"discontinuity"):
            self.frame(3,2020)
        self.policy.Image.open.return_value.__enter__.return_value.load.side_effect=ValueError("JPEG")
        with self.assertRaisesRegex(ValueError,"JPEG"):
            self.frame(3,1502)
        self.assertEqual(self.messages,[])

    def test_timer_wins_race_only_once(self):
        self.fixture_frames()
        first = self.session.flush_due(1500)
        self.assertTrue(first["flushed"])
        self.assertEqual(first["decision"]["observationFrameId"],2)
        self.assertIsNone(self.frame(3,1505)["decision"])
        self.assertEqual(self.messages,[])

    def test_live_worker_reports_real_frame_and_does_not_retimestamp(self):
        import time
        now = time.monotonic_ns()/1e6 - 40
        self.policy.Image.open.return_value.__enter__.return_value=MagicMock(
            format="JPEG",size=(2,2),width=2,height=2)
        self.actor.decide.side_effect=lambda *args:{}
        packet=dict(type="frame",frameId=17,timeMs=now,visualEnabled=False,jpeg="")
        out=io.StringIO()
        with contextlib.redirect_stdout(out), patch.object(sys,"argv",["stub","--device","cpu","--live-clock"]), \
                patch.object(sys,"stdin",SimpleNamespace(buffer=io.BytesIO((json.dumps(packet)+"\n").encode()))):
            self.assertEqual(self.policy.main(),0)
        ready, result=map(json.loads,out.getvalue().splitlines())
        self.assertEqual(result["decision"]["observationTimeMs"],now)
        self.assertEqual(result["pipeline"]["release"],"frame")
        self.assertEqual(result["pipeline"]["dueMs"],now)
        self.assertEqual(result["pipeline"]["samples"],1)
        self.assertLessEqual(result["pipeline"]["actorStartMs"],result["pipeline"]["actorEndMs"])
        self.assertLessEqual(result["pipeline"]["actorEndMs"],result["pipeline"]["readyMs"])
        self.assertGreaterEqual(result["pipeline"]["readyMs"],result["pipeline"]["readMs"])


    def live(self, seq, at, **kwargs):
        packet = dict(type="frame",frameId=seq,timeMs=at,visualEnabled=False,jpeg="",**kwargs)
        return self.session.receive_live(packet, lambda result, mode:self.messages.append((mode, result)))

    def test_live_gap_latches_until_newer_explicit_reset(self):
        self.fixture_frames()
        count = self.actor.decide.call_count
        row = self.live(3,2001)
        self.assertEqual(row,dict(type="observation_gap",reason="Camera clock discontinuity",
                                  frameId=3,timeMs=2001,policyVersion="fixture"))
        self.assertIsNone(self.session.flush_due(2010))
        self.assertEqual(self.live(4,2100)["reason"],"Window reset required")
        with self.assertRaisesRegex(ValueError,"did not advance"):
            self.live(4,2200,resetWindow=True)
        with self.assertRaisesRegex(ValueError,"discontinuity"):
            self.live(5,2100,resetWindow=True)
        self.assertEqual(self.messages,[])
        self.assertEqual(self.actor.decide.call_count,count)
        fresh = self.live(5,3500,resetWindow=True)
        self.assertEqual(fresh["decision"],dict(size=1,slot=0,observationFrameId=5,observationTimeMs=3500))
        self.assertFalse(self.session.needs_reset)
        self.assertEqual(self.actor.reset_window.call_count,2)

    def test_live_skipped_slot_never_runs_old_batch(self):
        self.fixture_frames()
        count = self.actor.decide.call_count
        row = self.live(3,2000)
        self.assertEqual(row["reason"],"Missed a PPO decision")
        self.assertEqual(self.actor.decide.call_count,count)
        self.assertEqual(self.messages,[])

    def test_live_no_new_sample_and_model_fault_are_distinct(self):
        self.fixture_frames()
        self.session = self.policy.FrameSession(self.actor)
        self.live(1,1000)
        self.assertEqual(self.live(2,1501)["reason"],"No fresh camera observation in decision window")
        self.actor.decide.side_effect=RuntimeError("CUDA fault")
        with self.assertRaisesRegex(RuntimeError,"CUDA fault"):
            self.live(3,1600,resetWindow=True)

    def test_live_bad_jpeg_on_late_frame_is_fatal(self):
        self.fixture_frames()
        self.policy.Image.open.return_value.__enter__.return_value.load.side_effect=ValueError("invalid JPEG")
        with self.assertRaisesRegex(ValueError,"invalid JPEG"):
            self.live(3,2400)

    def test_live_main_keeps_same_worker_after_camera_gap(self):
        self.policy.Image.open.return_value.__enter__.return_value=MagicMock(
            format="JPEG",size=(2,2),width=2,height=2)
        self.actor.decide.side_effect=lambda *args:{}
        packets = [dict(type="frame",frameId=i,timeMs=t,visualEnabled=False,jpeg="",resetWindow=reset)
                   for i,t,reset in [(1,1000,False),(2,1800,False),(3,2000,False),(4,2800,True)]]
        data = ("\n".join(map(json.dumps,packets))+"\n").encode()
        out=io.StringIO()
        with contextlib.redirect_stdout(out), patch.object(sys,"argv",["stub","--device","cpu","--live-clock"]), \
                patch.object(sys,"stdin",SimpleNamespace(buffer=io.BytesIO(data))):
            self.assertEqual(self.policy.main(),0)
        rows=list(map(json.loads,out.getvalue().splitlines()))
        self.assertEqual([r["type"] for r in rows],["ready","sample","observation_gap","observation_gap","sample"])
        self.assertEqual(rows[-1]["decision"]["observationFrameId"],4)
        self.policy.CinemaActor.assert_called_once()


if __name__ == "__main__":
    unittest.main()
