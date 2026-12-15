"""Score models/healthy_bleached.onnx on the NOAA test patches, run exactly as on the vehicle (OpenCV).  python3 tools/evaluate.py"""
import glob
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "marvis"))


def main():
    import cv2
    from marvis import coral
    net = coral.Onnx(os.path.join(ROOT, "models", "healthy_bleached.onnx"), ("healthy", "bleached"))
    table = {t: dict(healthy=0, bleached=0) for t in ("healthy", "bleached")}
    sure = sure_right = 0
    for truth, folder in (("healthy", "CORAL"), ("bleached", "CORAL_BL")):
        for f in sorted(glob.glob(os.path.join(ROOT, "training", "data", "noaa", "test", folder, "*"))):
            said, p = net(cv2.imread(f))
            table[truth][said] += 1
            if p >= 0.7:
                sure += 1
                sure_right += said == truth
    n = sum(sum(r.values()) for r in table.values())
    out = dict(images=n, accuracy_pct=round(100 * sum(table[t][t] for t in table) / n, 1),
               balanced_accuracy_pct=round(50 * sum(table[t][t] / sum(table[t].values()) for t in table), 1),
               bleached_found_pct=round(100 * table["bleached"]["bleached"] / sum(table["bleached"].values()), 1),
               bleached_calls_right_pct=round(100 * table["bleached"]["bleached"] / max(1, table["bleached"]["bleached"] + table["healthy"]["bleached"]), 1),
               confident_share_pct=round(100 * sure / n, 1), confident_accuracy_pct=round(100 * sure_right / max(1, sure), 1),
               confusion_truth_then_said=table)
    print(json.dumps(out, indent=1))
    with open(os.path.join(ROOT, "models", "healthy_bleached_test.json"), "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
