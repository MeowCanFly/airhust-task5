#!/usr/bin/env python3
"""Export trained pad models to ONNX with identical export settings."""

import argparse
import json
from pathlib import Path

from ultralytics import YOLO


PAD_DIR = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--models", nargs="+", default=["v8n", "26n"], choices=["v8n", "26n"])
    args = parser.parse_args()

    for tag in args.models:
        run_dir = PAD_DIR / "runs" / f"pad_{tag}"
        weights = run_dir / "weights" / "best.pt"
        model = YOLO(str(weights))
        output = model.export(
            format="onnx",
            imgsz=640,
            device="cpu",
            opset=12,
            simplify=True,
            dynamic=False,
            half=False,
        )
        report = {
            "model": f"yolo{tag}",
            "weights": str(weights),
            "onnx": str(output),
            "onnx_bytes": Path(output).stat().st_size,
            "opset": 12,
            "imgsz": 640,
        }
        (run_dir / "export_report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
