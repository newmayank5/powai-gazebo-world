"""Target trajectory predictors, working on world-frame positions in metres."""
from collections import deque

import numpy as np


class Predictor:
    def __init__(self, model_path=''):
        self.history = deque(maxlen=20)  # (time, xyz)

    def update(self, t, position):
        if self.history and t - self.history[-1][0] > 1.0:
            self.history.clear()  # stale track
        self.history.append((t, np.asarray(position, float)))

    def velocity(self):
        """Least-squares straight-line fit over the recent history."""
        if len(self.history) < 3:
            return np.zeros(3)
        t = np.array([h[0] for h in self.history])
        p = np.array([h[1] for h in self.history])
        t = t - t.mean()
        if not (t ** 2).sum() > 1e-6:
            return np.zeros(3)
        return (t[:, None] * (p - p.mean(axis=0))).sum(axis=0) / (t ** 2).sum()

    def predict(self, dt):
        """Position dt seconds after the last update."""
        return self.history[-1][1] + self.velocity() * dt


class OnnxPredictor(Predictor):
    """Model: input 1x20x3 recent positions relative to the last one, output 1x3 offset
    one prediction step ahead. Falls back to the line fit until the history is full."""

    def __init__(self, model_path=''):
        super().__init__(model_path)
        import onnxruntime
        self.session = onnxruntime.InferenceSession(model_path)

    def predict(self, dt):
        if len(self.history) < self.history.maxlen:
            return super().predict(dt)
        last = self.history[-1][1]
        x = np.array([h[1] - last for h in self.history], np.float32)[None]
        return last + self.session.run(None, {self.session.get_inputs()[0].name: x})[0].reshape(3)


BUILTIN = {'velocity': Predictor, 'onnx': OnnxPredictor}
