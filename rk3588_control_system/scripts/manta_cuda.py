"""Optional Orin CUDA preprocessing. Keep one stereo job per captured frame."""
import ctypes as c
from threading import local, Lock
_vpi_lock = Lock()
_match_state = local()
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import sys
import numpy as np

LIB = Path(__file__).with_name('manta_pixels.so')
PTR = c.c_void_p
_template_warned = False


def check(code):
    if code:
        raise RuntimeError(f'CUDA preprocessing error {code}')


def template_match(image, template, method):
    """Use OpenCV CUDA template matching and keep a CPU compatibility path."""
    global _template_warned
    import cv2
    if os.getenv('MANTA_CUDA_MATCH', '1') == '0':
        return cv2.matchTemplate(image, template, method)
    try:
        if not hasattr(cv2, 'cuda') or cv2.cuda.getCudaEnabledDeviceCount() < 1:
            if (method != cv2.TM_CCOEFF_NORMED or image.ndim != 2 or template.ndim != 2
                    or image.dtype != np.uint8 or template.dtype != np.uint8
                    or image.size > 1280*720 or not 0 < template.size <= 65535
                    or int(template.min()) == int(template.max())
                    or any(a < b for a, b in zip(image.shape, template.shape))):
                return cv2.matchTemplate(image, template, method)
            if getattr(_match_state, "failed", False):
                return cv2.matchTemplate(image, template, method)
            if not hasattr(_match_state, "ncc"):
                _match_state.ncc = GrayNCC()
            return _match_state.ncc.run(image, template)
        source = cv2.cuda_GpuMat()
        pattern = cv2.cuda_GpuMat()
        source.upload(np.ascontiguousarray(image))
        pattern.upload(np.ascontiguousarray(template))
        matcher = cv2.cuda.createTemplateMatching(cv2.CV_8UC1, method)
        return matcher.match(source, pattern).download()
    except Exception as exc:
        _match_state.failed = True
        if not _template_warned:
            _template_warned = True
            print(f'CUDA template matching unavailable, CPU fallback: {exc}',
                  file=sys.stderr, flush=True)
        return cv2.matchTemplate(image, template, method)


class Buffers:
    def __init__(self, stream, libpath):
        if os.getenv('MANTA_CUDA_PIXELS', '1') == '0':
            raise RuntimeError('disabled by MANTA_CUDA_PIXELS')
        self.lib = c.CDLL(str(libpath))
        self.lib.manta_planar.argtypes = [PTR, PTR, c.c_int, PTR]
        self.lib.manta_remap.argtypes = [PTR, PTR, PTR, PTR, c.c_int, PTR]
        self.cuda = c.CDLL('libcudart.so.12')
        self.owned = stream is None
        self.ptrs = []
        if self.owned:
            stream = PTR()
            check(self.cuda.cudaStreamCreateWithFlags(c.byref(stream), 1))
        self.stream = stream

    def alloc(self, size):
        ptr = PTR()
        check(self.cuda.cudaMalloc(c.byref(ptr), c.c_size_t(size)))
        self.ptrs.append(ptr)
        return ptr

    def upload(self, ptr, array):
        check(self.cuda.cudaMemcpyAsync(ptr, PTR(array.ctypes.data), c.c_size_t(array.nbytes), 1, self.stream))

    def close(self):
        if self.stream:
            self.cuda.cudaStreamSynchronize(self.stream)
            while self.ptrs:
                self.cuda.cudaFree(self.ptrs.pop())
            if self.owned:
                self.cuda.cudaStreamDestroy(self.stream)
            self.stream = None


class GrayNCC(Buffers):
    """One CUDA stream and scratch buffers per worker thread."""
    def __init__(self):
        super().__init__(None, LIB)
        self.fn = self.lib.manta_ncc
        self.fn.argtypes = [PTR, PTR, PTR, c.c_int, c.c_int, c.c_int, c.c_int, PTR]
        self.src = self.alloc(1280*720)
        self.ref = self.alloc(65535)
        self.dst = self.alloc(1280*720*4)

    def run(self, image, template):
        image = np.ascontiguousarray(image)
        template = np.ascontiguousarray(template)
        h, w = image.shape
        th, tw = template.shape
        output = np.empty((h-th+1, w-tw+1), np.float32)
        self.upload(self.src, image)
        self.upload(self.ref, template)
        check(self.fn(self.src, self.ref, self.dst, w, h, tw, th, self.stream))
        check(self.cuda.cudaMemcpyAsync(PTR(output.ctypes.data), self.dst, c.c_size_t(output.nbytes), 2, self.stream))
        check(self.cuda.cudaStreamSynchronize(self.stream))
        return output

    def __del__(self):
        if getattr(self, 'stream', None):
            self.close()


class RGBUpload(Buffers):
    """Write to the engine's input binding on its inference stream."""
    def __init__(self, stream, libpath=LIB):
        super().__init__(stream, libpath)
        # Reuse the same scratch space for full eyes and occasional RGB crops.
        self.eye_kernel = getattr(self.lib, 'manta_eye640', None)
        if self.eye_kernel is not None:
            self.eye_kernel.argtypes = [PTR, PTR, c.c_int, c.c_int, PTR]
        self.crop_kernel = getattr(self.lib, 'manta_crop640', None)
        if self.crop_kernel is not None:
            self.crop_kernel.argtypes = [PTR, PTR, c.c_int, c.c_int, c.c_int,
                                         c.c_int, c.c_int, c.c_int, c.c_int, PTR]
        self.rgb = self.alloc(720*1280*3
                              if self.eye_kernel is not None or self.crop_kernel is not None
                              else 640*640*3)

    def send_eye(self, eye, dst, dtype):
        """Gather a single eye from a stereo frame, preserving its row pitch."""
        if (self.eye_kernel is None or eye.shape != (720,1280,3)
                or eye.dtype != np.uint8 or dtype not in (np.float16,np.float32)):
            return False
        # upright_eye gives tracking code a logical 180-degree view. Undo
        # both negative strides before DMA so the source is the raw top left.
        rotate = eye.strides[0] < 0 and eye.strides[1] == -3
        raw = eye[::-1, ::-1] if rotate else eye
        row_bytes = 1280 * 3
        if raw.strides[1:] != (3,1) or raw.strides[0] < row_bytes:
            return False
        # The pointer selects left/right. CUDA copies just 3840 bytes from
        # each original row, skipping the opposite eye and any row padding.
        check(self.cuda.cudaMemcpy2DAsync(
            self.rgb, c.c_size_t(row_bytes), PTR(raw.ctypes.data), c.c_size_t(raw.strides[0]),
            c.c_size_t(row_bytes), c.c_size_t(720), 1, self.stream))
        check(self.eye_kernel(self.rgb, dst, dtype.itemsize, int(rotate), self.stream))
        return True

    def send_crop(self, image, dst, dtype):
        """Resize, BGR-to-RGB, normalize, and letterbox a detector crop on CUDA."""
        if (self.crop_kernel is None or image.ndim != 3 or image.shape[2] != 3
                or image.dtype != np.uint8 or dtype not in (np.float16, np.float32)):
            return False
        image = np.ascontiguousarray(image)
        h, w = image.shape[:2]
        if not 0 < h <= 720 or not 0 < w <= 1280:
            return False
        scale = min(640 / w, 640 / h)
        resized_w, resized_h = round(w * scale), round(h * scale)
        off_x, off_y = (640 - resized_w) // 2, (640 - resized_h) // 2
        check(self.cuda.cudaMemcpy2DAsync(
            self.rgb, c.c_size_t(1280 * 3), PTR(image.ctypes.data),
            c.c_size_t(image.strides[0]), c.c_size_t(w * 3), c.c_size_t(h),
            1, self.stream))
        check(self.crop_kernel(self.rgb, dst, w, h, resized_w, resized_h,
                               off_x, off_y, dtype.itemsize, self.stream))
        return True

    def send(self, rgb, dst, dtype):
        if (rgb.shape != (640,640,3) or rgb.dtype != np.uint8
                or not rgb.flags.c_contiguous or dtype not in (np.float16,np.float32)):
            return False
        self.upload(self.rgb, rgb)
        check(self.lib.manta_planar(self.rgb, dst, dtype.itemsize, self.stream))
        return True


class Rectify(Buffers):
    def __init__(self, probe, depth, libpath=LIB):
        super().__init__(None, libpath)
        try:
            self.input = self.alloc(720*2560*3)
            self.remap_generic = getattr(self.lib, 'manta_remap_generic', None)
            if self.remap_generic is not None:
                self.remap_generic.argtypes = [PTR, PTR, PTR, PTR, c.c_int,
                                               c.c_int, c.c_int, c.c_int, PTR]
            self.eyes = []
            for index, maps in enumerate((probe.left_maps, depth.left_maps, depth.right_maps)):
                xy, frac = maps
                shape = frac.shape
                if (xy.shape != (*shape,2) or xy.dtype != np.int16 or frac.dtype != np.uint16
                        or not all(a.flags.c_contiguous for a in maps)
                        or len(shape) != 2 or not (0 < shape[0] <= 720 and 0 < shape[1] <= 1280)):
                    raise ValueError('unsupported OpenCV map format')
                base, weights = self.alloc(xy.nbytes), self.alloc(frac.nbytes)
                self.upload(base, xy)
                self.upload(weights, frac)
                out_shape = (*shape,3) if index == 0 else shape
                self.eyes.append((base, weights, self.alloc(int(np.prod(out_shape))), out_shape))
            check(self.cuda.cudaStreamSynchronize(self.stream))
        except Exception:
            self.close()
            raise

    def run(self, frame, color, depth=True):
        if frame.shape != (720,2560,3) or frame.dtype != np.uint8 or not frame.flags.c_contiguous:
            raise ValueError('unsupported stereo input')
        self.upload(self.input, frame)
        result = [None]*3
        for index, (base, weights, dst, shape) in enumerate(self.eyes):
            if index == 0 and not color:
                continue
            if index > 0 and not depth:
                continue
            if self.remap_generic is not None:
                height, width = shape[:2]
                source_x = 1280 if index == 2 else 0
                check(self.remap_generic(self.input, base, weights, dst,
                                         width, height, source_x, int(index != 0),
                                         self.stream))
            else:
                # Old libraries support only the validated 640x360 + 480x270
                # calibration layout.
                if ((index == 0 and shape[:2] != (360, 640))
                        or (index > 0 and shape[:2] != (270, 480))):
                    raise RuntimeError('generic CUDA remap kernel is required for this calibration')
                check(self.lib.manta_remap(self.input, base, weights, dst,
                                           index, self.stream))
            out = result[index] = np.empty(shape, np.uint8)
            check(self.cuda.cudaMemcpyAsync(PTR(out.ctypes.data), dst, c.c_size_t(out.nbytes), 2, self.stream))
        check(self.cuda.cudaStreamSynchronize(self.stream))
        return result


def match(depth, left, right):
    """CPU compatibility path for boards without VPI stereo support."""
    return (depth.left_matcher.compute(left, right) / 16.0,
            depth.right_matcher.compute(right, left) / 16.0)


class VpiDisparity:
    """Run both rectified disparity passes on the CUDA backend.

    VPI returns signed Q10.5 disparity. The rest of MANTA expects the same
    sign convention as the two OpenCV matchers, with the right map negative.
    Only the final disparity arrays are copied back to the Python worker.
    """
    def __init__(self, depth):
        if os.getenv('MANTA_CUDA_STEREO', '1') == '0':
            raise RuntimeError('disabled by MANTA_CUDA_STEREO')
        import vpi
        maxdisp = int(getattr(depth, 'num_disparities', 64))
        if maxdisp < 16 or maxdisp > 256 or maxdisp % 16:
            raise ValueError(f'unsupported VPI disparity range {maxdisp}')
        self.vpi = vpi
        self.maxdisp = maxdisp

    def __call__(self, left, right):
        # Multiple preview lanes share the VPI Python allocation cache.
        with _vpi_lock:
            return self._compute(left, right)

    def _compute(self, left, right):
        if (left.dtype != np.uint8 or right.dtype != np.uint8
                or left.shape != right.shape or left.ndim != 2):
            raise ValueError('VPI expects a same-size uint8 stereo pair')
        # Bound scratch space on shared-memory Orin. Synchronize and copy
        # each direction before submitting the other, reuse one VPI shape.
        depth_bucket = 64 if self.maxdisp <= 64 else 128 if self.maxdisp <= 128 else 256
        rows, cols = left.shape
        limit = max(40, (480 * 270 * 64 // depth_bucket) // cols)
        height = min(rows, limit)
        key = (height, cols, self.maxdisp)
        if getattr(_match_state, "vpi_shape", None) != key:
            self.vpi.clear_cache()
            _match_state.vpi_shape = key
        def direction(first, second):
            def calc(a, b):
                one = self.vpi.asimage(np.ascontiguousarray(a))
                two = self.vpi.asimage(np.ascontiguousarray(b))
                view = self.vpi.stereodisp(one, two, maxdisp=self.maxdisp, window=5)
                return view.cpu().astype(np.float32) / 32.0
            if height == rows:
                return calc(first, second)
            # Overlap rows at the internal boundaries so the matching window
            # always sees the surrounding texture. Keep the sensor coordinates.
            out = np.empty(first.shape, np.float32)
            start = 0
            while start < rows:
                top = max(0, min(start-10, rows-height))
                end = rows if top+height == rows else top+height-10
                section = calc(first[top:top+height], second[top:top+height])
                out[start:end] = section[start-top:end-top]
                start = end
            return out
        with self.vpi.Backend.CUDA:
            forward = direction(left, right)
            reverse = direction(right[:, ::-1], left[:, ::-1])[:, ::-1]
        valid_forward = (forward > 0) & (forward < self.maxdisp)
        valid_reverse = (reverse > 0) & (reverse < self.maxdisp)
        return (np.where(valid_forward, forward, -1.0),
                np.where(valid_reverse, -reverse, -float(self.maxdisp)))


class StereoPipeline:
    """The worker joins each future before publishing or reading another pair."""
    def __init__(self, probe, depth, libpath=LIB):
        self.probe, self.depth = probe, depth
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='stereo-sgbm')
        self.gpu = self.pending = self.matcher = None
        try:
            self.gpu = Rectify(probe, depth, libpath)
            # The calibrated 01 control worker uses distinct color and depth
            # maps. Its correction and reciprocal checks assume OpenCV SGBM.
            # Use CUDA for both remaps and keep that exact disparity source.
            if probe is not depth:
                print('01 CUDA remap + calibrated SGBM enabled', file=sys.stderr, flush=True)
                return
            try:
                self.matcher = VpiDisparity(depth)
            except (ImportError, AttributeError, OSError, RuntimeError, ValueError) as exc:
                print(f'Stereo CUDA remap enabled; VPI unavailable, CPU SGBM fallback: {exc}',
                      file=sys.stderr, flush=True)
            else:
                print('Stereo CUDA remap + VPI CUDA disparity enabled',
                      file=sys.stderr, flush=True)
        except (OSError, AttributeError, ValueError, RuntimeError) as exc:
            self.fallback(exc)

    def fallback(self, exc):
        if self.gpu is not None:
            self.gpu.close()
            self.gpu = None
        print(f'Stereo CPU preprocessing: {exc}', file=sys.stderr, flush=True)

    def start(self, pair, color):
        if self.pending is not None and not self.pending.done():
            raise RuntimeError('previous stereo job still running')
        if self.gpu is not None:
            try:
                image, left, right = self.gpu.run(pair, color)
            except (OSError, ValueError, RuntimeError) as exc:
                self.fallback(exc)
            else:
                self.pending = self.pool.submit(self._match, left, right)
                return image, self.pending
        cpu = getattr(self.depth, 'disparities_cpu', self.depth.disparities)
        self.pending = self.pool.submit(cpu, pair)
        rectify = getattr(self.probe, 'rectify_left_cpu', self.probe.rectify_left)
        return rectify(pair) if color else None, self.pending

    def rectify_left(self, pair):
        if self.gpu is not None:
            try:
                return self.gpu.run(pair, True, False)[0]
            except (OSError, ValueError, RuntimeError) as exc:
                self.fallback(exc)
        return self.probe.rectify_left(pair)

    def rectify_gray(self, pair):
        if self.gpu is not None:
            try:
                result = self.gpu.run(pair, False, True)
                if result[1] is not None and result[2] is not None:
                    return result[1], result[2]
            except (OSError, ValueError, RuntimeError) as exc:
                self.fallback(exc)
        return None

    def _match(self, left, right):
        if self.matcher is not None:
            try:
                return self.matcher(left, right)
            except (OSError, ValueError, RuntimeError, AttributeError) as exc:
                # Keep the process alive on a driver/VPI failure. The next
                # frame uses the known-good OpenCV matcher while retaining the
                # CUDA remap path.
                self.matcher = None
                print(f'Stereo VPI disparity failed; CPU SGBM fallback: {exc}',
                      file=sys.stderr, flush=True)
        return match(self.depth, left, right)

    def close(self):
        self.pool.shutdown(wait=True)
        if self.gpu is not None:
            self.gpu.close()
            self.gpu = None
