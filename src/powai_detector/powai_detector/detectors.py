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


class OnnxYoloDetector(Detector):
    """An Ultralytics YOLO model exported to ONNX: input 1x3xSxS, output 1x(4+classes)xN."""
    threshold = 0.35

    def __init__(self, model_path=''):
        super().__init__(model_path)
        import ast

        import onnxruntime
        options = onnxruntime.SessionOptions()
        # By default it takes every core and busy-waits, which starves the simulator.
        options.intra_op_num_threads = 4
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = onnxruntime.InferenceSession(model_path, options,
                                                    providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0].name
        self.size = self.session.get_inputs()[0].shape[2]
        self.names = ast.literal_eval(
            self.session.get_modelmeta().custom_metadata_map.get('names', '{}'))

    def detect(self, rgb):
        import cv2
        height, width = rgb.shape[:2]
        scale = self.size / max(height, width)
        w, h = round(width * scale), round(height * scale)
        left, top = (self.size - w) // 2, (self.size - h) // 2
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[top:top + h, left:left + w] = cv2.resize(rgb, (w, h))
        x = canvas.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.session.run(None, {self.input: x})[0][0]
        return self.decode(out, scale, left, top)

    def decode(self, out, scale, left, top):
        import cv2
        scores, classes = out[4:].max(axis=0), out[4:].argmax(axis=0)
        keep = scores >= self.threshold
        boxes, scores, classes = out[:4, keep].T, scores[keep], classes[keep]
        if not len(scores):
            return []
        corners = [[float(u - w / 2), float(v - h / 2), float(w), float(h)] for u, v, w, h in boxes]
        chosen = cv2.dnn.NMSBoxes(corners, scores.astype(float).tolist(), self.threshold, 0.45)
        found = [Detection(float((boxes[i][0] - left) / scale), float((boxes[i][1] - top) / scale),
                           float(boxes[i][2] / scale), float(boxes[i][3] / scale), float(scores[i]))
                 for i in np.asarray(chosen).reshape(-1)
                 if not self.target_class or self.names.get(int(classes[i])) == self.target_class]
        return sorted(found, key=lambda d: -d.score)


def yolo(model_path=''):
    """detector:=yolo. ONNX files run with onnxruntime, .pt files with ultralytics."""
    if model_path.lower().endswith('.onnx'):
        return OnnxYoloDetector(model_path)
    return YoloDetector(model_path)


BUILTIN = {'color': ColorDetector, 'onnx': OnnxDetector, 'torch': TorchDetector, 'yolo': yolo}


def load(name, builtin, model_path=''):
    if name in builtin:
        return builtin[name](model_path)
    module, _, cls = name.partition(':')
    return getattr(importlib.import_module(module), cls)(model_path)
