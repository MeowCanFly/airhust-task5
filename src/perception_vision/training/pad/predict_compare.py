#!/usr/bin/env python3
"""Print class labels and confidences for representative pad images."""

import argparse
import json
from pathlib import Path

from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("weights", type=Path)
    parser.add_argument("--images", type=Path, required=True)
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    model = YOLO(str(args.weights), task="detect")
    image_paths = sorted(
        path for path in args.images.iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    report = []
    for result in model.predict(
        source=[str(path) for path in image_paths],
        device=args.device,
        imgsz=640,
        conf=args.conf,
        verbose=False,
    ):
        detections = []
        for box in result.boxes:
            detections.append({
                "label": result.names[int(box.cls)],
                "confidence": round(float(box.conf), 6),
                "xyxy": [round(float(value), 2) for value in box.xyxy[0]],
            })
        report.append({"image": result.path, "detections": detections})

    text = json.dumps(report, indent=2) + "\n"
    if args.output:
        args.output.write_text(text)
    print(text, end="")


if __name__ == "__main__":
    main()
