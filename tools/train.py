"""Train model B (healthy or bleached) on the NOAA patches: YOLOv8n-cls, then export to ONNX.
    PYTHONPATH=.train_libs PYTHONNOUSERSITE=1 python3 tools/train.py [epochs]
Ends in models/healthy_bleached.onnx. Score it with tools/evaluate.py (which uses OpenCV, as the vehicle does)."""
import os
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    from ultralytics import YOLO, settings
    settings.update(dict(sync=False))                         # send nothing anywhere
    os.chdir(os.path.join(ROOT, "training"))
    data = os.path.join(ROOT, "training", "data", "noaa")
    model = YOLO("yolov8n-cls.pt")                            # ImageNet start weights
    model.train(data=data, epochs=int(sys.argv[1]) if len(sys.argv) > 1 else 25, imgsz=224, batch=64, workers=4, seed=0,
                project=os.path.join(ROOT, "training", "runs"), name="healthy_bleached", exist_ok=True, patience=8, plots=True)
    best = YOLO(os.path.join(ROOT, "training", "runs", "healthy_bleached", "weights", "best.pt"))
    onnx = best.export(format="onnx", imgsz=224, opset=12, simplify=False)
    os.makedirs(os.path.join(ROOT, "models"), exist_ok=True)
    shutil.copy(onnx, os.path.join(ROOT, "models", "healthy_bleached.onnx"))
    print("model written: models/healthy_bleached.onnx")


if __name__ == "__main__":
    main()
