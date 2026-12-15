"""Coral judging for one square of seabed, run with OpenCV only (no PyTorch needed at run time).

Model A, coral or not:  `models/coral_or_not.onnx` if it exists. There is NO trained model A yet, so a STAND-IN rule is used:
    the simulator's sand is smooth and coral is strongly textured. It is not valid on a real reef.
Model B, healthy or bleached:  `models/healthy_bleached.onnx`, a YOLOv8n classifier trained on the public NOAA patches."""
import os
import cv2
import numpy as np

SIZE = 224
TEXTURE_THRESHOLD = 13.0       # grey-level spread above which the stand-in calls a square coral


class Onnx:
    def __init__(self, path, classes):
        self.net, self.classes = cv2.dnn.readNetFromONNX(path), classes

    def __call__(self, bgr):
        """-> (class name, probability). Same preparation as in training: 224 px, RGB, 0..1."""
        blob = cv2.dnn.blobFromImage(cv2.resize(bgr, (SIZE, SIZE)), 1 / 255.0, (SIZE, SIZE), swapRB=True)
        self.net.setInput(blob)
        p = self.net.forward().reshape(-1)
        k = int(np.argmax(p))
        return self.classes[k], float(p[k])


def texture(bgr):
    """how busy a square looks, ignoring single-pixel noise"""
    g = cv2.GaussianBlur(cv2.resize(bgr, (64, 64), interpolation=cv2.INTER_AREA), (3, 3), 0)
    return float(cv2.cvtColor(g, cv2.COLOR_BGR2GRAY).std())


class Judge:
    def __init__(self, folder, threshold=TEXTURE_THRESHOLD):
        a, b = os.path.join(folder, "coral_or_not.onnx"), os.path.join(folder, "healthy_bleached.onnx")
        self.a = Onnx(a, ("coral", "sand")) if os.path.isfile(a) else None
        self.b = Onnx(b, ("healthy", "bleached")) if os.path.isfile(b) else None
        self.threshold = threshold

    def describe(self):
        return dict(coral_or_not="trained model" if self.a else "stand-in rule (simulator only)",
                    healthy_bleached="YOLOv8n trained on NOAA patches" if self.b else "not trained yet")

    def __call__(self, bgr):
        """-> (label, confidence) with label sand | healthy | bleached"""
        if self.a:
            name, p = self.a(bgr)
            if name == "sand":
                return "sand", p
        else:
            t = texture(bgr)
            if t < self.threshold:
                return "sand", min(0.99, 0.55 + (self.threshold - t) / self.threshold)
        if not self.b:
            return "healthy", 0.0                      # no model: zero confidence sends it to the review queue
        return self.b(bgr)
