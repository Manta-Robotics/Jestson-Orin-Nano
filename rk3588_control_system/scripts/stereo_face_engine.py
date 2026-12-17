"""TensorRT backend for UltraFace. Use the existing preprocessing and NMS."""
from pathlib import Path
import numpy as np


class FaceEngineNet:
    def __init__(self, path):
        import tensorrt as trt
        import torch
        self.torch = torch
        self.log = trt.Logger(trt.Logger.ERROR)
        self.runtime = trt.Runtime(self.log)
        self.engine = self.runtime.deserialize_cuda_engine(Path(path).read_bytes())
        if self.engine is None:
            raise ValueError("Cannot load UltraFace engine")
        expected = {"input": (1, 3, 240, 320), "scores": (1, 4420, 2), "boxes": (1, 4420, 4)}
        if self.engine.num_io_tensors != len(expected):
            raise ValueError("Unexpected UltraFace bindings")
        self.context = self.engine.create_execution_context()
        self.buffers = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            is_input = self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT
            if (expected.get(name) != shape or is_input != (name == "input")
                    or self.engine.get_tensor_dtype(name) != trt.float32):
                raise ValueError("Unexpected UltraFace tensor " + name)
            tensor = self.buffers[name] = torch.empty(shape, device="cuda:0", dtype=torch.float32)
            if not self.context.set_tensor_address(name, tensor.data_ptr()):
                raise RuntimeError("Cannot bind " + name)

    def setInput(self, blob):
        if blob.shape != (1, 3, 240, 320) or blob.dtype != np.float32:
            raise ValueError("Unexpected face input")
        self.buffers["input"].copy_(self.torch.from_numpy(blob))

    def forward(self, names):
        stream = self.torch.cuda.current_stream(0)
        if not self.context.execute_async_v3(stream.cuda_stream):
            raise RuntimeError("UltraFace inference failed")
        return [self.buffers[name].cpu().numpy() for name in names]


def make_face_detector(path):
    from face_track import UltraFaceDetector

    class StereoFaceEngine(UltraFaceDetector):
        def __init__(self):
            self.input_width, self.input_height = 320, 240
            self.conf, self.iou = .65, .3
            self.net = FaceEngineNet(path)
            self.output_names = ("boxes", "scores")

    return StereoFaceEngine()
