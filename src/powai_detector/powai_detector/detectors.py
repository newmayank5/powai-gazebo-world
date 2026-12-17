"""Target detectors. Each one turns an RGB image into a list of Detection.

To add your own, subclass Detector and run with detector:=my_module:MyClass.
"""
import importlib
from dataclasses import dataclass

import numpy as np


@dataclass
class Detection:
    u: float  # box centre, pixels
    v: float
    w: float
    h: float
    score: float


class Detector:
    target_class = ''  # keep only this class name; empty keeps everything

    def __init__(self, model_path=''):
        self.model_path = model_path

    def detect(self, rgb):
        """rgb: HxWx3 uint8 array. Returns a list of Detection."""
        raise NotImplementedError


class ColorDetector(Detector):
    """Finds the magenta target drone. A stand-in until you have a trained network."""

    def detect(self, rgb):
        r, g, b = (rgb[..., i].astype(np.int16) for i in range(3))
        mask = (r - g > 50) & (b - g > 50)
        ys, xs = np.nonzero(mask)
        if len(xs) < 6:
            return []
        w, h = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        return [Detection(float(np.median(xs)), float(np.median(ys)), float(w), float(h), 1.0)]


class _NetworkDetector(Detector):
    """Shared pre/post-processing.

    Expected model: input 1x3xSxS float in 0..1; output Nx5 (or 1xNx5) rows of
    x1, y1, x2, y2, score in input-image pixels. Change these two methods if yours differs.
    """
    size = 640
    threshold = 0.4

    def preprocess(self, rgb):
        h, w = rgb.shape[:2]
        rows = np.arange(self.size) * h // self.size
        cols = np.arange(self.size) * w // self.size
        image = rgb[rows][:, cols].astype(np.float32) / 255.0
        return image.transpose(2, 0, 1)[None].copy()

    def postprocess(self, out, shape):
        sx, sy = shape[1] / self.size, shape[0] / self.size
        found = [Detection((x1 + x2) / 2 * sx, (y1 + y2) / 2 * sy, (x2 - x1) * sx,
                           (y2 - y1) * sy, float(s))
                 for x1, y1, x2, y2, s in np.asarray(out).reshape(-1, 5) if s >= self.threshold]
        return sorted(found, key=lambda d: -d.score)

    def detect(self, rgb):
        return self.postprocess(self.infer(self.preprocess(rgb)), rgb.shape)


class OnnxDetector(_NetworkDetector):
    def __init__(self, model_path=''):
        super().__init__(model_path)
        import onnxruntime
        self.session = onnxruntime.InferenceSession(model_path)

    def infer(self, x):
        return self.session.run(None, {self.session.get_inputs()[0].name: x})[0]


class TorchDetector(_NetworkDetector):
    """Loads a TorchScript file."""

    def __init__(self, model_path=''):
        super().__init__(model_path)
        import torch
        self.torch = torch
        self.model = torch.jit.load(model_path).eval()

    def infer(self, x):
        with self.torch.no_grad():
            return self.model(self.torch.from_numpy(x)).cpu().numpy()


class YoloDetector(Detector):
    """Ultralytics weights: YOLO, or RT-DETR (a transformer) if the file name has "rtdetr".

    Needs the ultralytics package, which pixi.toml does not install.
    """
    threshold = 0.4

    def __init__(self, model_path=''):
        super().__init__(model_path)
        if not model_path:
            raise ValueError('set model_path to your trained weights, e.g. drone.pt')
        import ultralytics
        transformer = 'rtdetr' in model_path.lower().replace('-', '')
        self.model = (ultralytics.RTDETR if transformer else ultralytics.YOLO)(model_path)

    def detect(self, rgb):
        # Ultralytics expects numpy images in BGR order.
        result = self.model(rgb[..., ::-1].copy(), conf=self.threshold, verbose=False)[0]
        found = [Detection(float(u), float(v), float(w), float(h), float(score))
                 for (u, v, w, h), score, index in zip(result.boxes.xywh.tolist(),
                                                       result.boxes.conf.tolist(),
                                                       result.boxes.cls.tolist())
                 if not self.target_class or result.names[int(index)] == self.target_class]
        return sorted(found, key=lambda d: -d.score)


BUILTIN = {'color': ColorDetector, 'onnx': OnnxDetector, 'torch': TorchDetector,
           'yolo': YoloDetector}


def load(name, builtin, model_path=''):
    if name in builtin:
        return builtin[name](model_path)
    module, _, cls = name.partition(':')
    return getattr(importlib.import_module(module), cls)(model_path)
