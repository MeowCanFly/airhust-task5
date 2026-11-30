#!/usr/bin/env python3
"""Train YOLO versions with an identical dataset and training configuration."""

import argparse
import json
from pathlib import Path

from ultralytics import YOLO


PAD_DIR = Path(__file__).resolve().parent
MODEL_NAMES = {
    "yolov8n.pt": "v8n",
    "yolo26n.pt": "26n",
}


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--models", nargs="+", default=list(MODEL_NAMES),
                        choices=list(MODEL_NAMES))
    parser.add_argument("--weights", type=Path, default=PAD_DIR / "weights",
                        help="Optional directory containing pretrained weights")
    return parser.parse_args()


def metrics_dict(metrics):
    return {
        "precision": float(metrics.box.mp),
        "recall": float(metrics.box.mr),
        "map50": float(metrics.box.map50),
        "map50_95": float(metrics.box.map),
        "per_class_map50_95": [float(value) for value in metrics.box.maps],
    }


def main():
    args = parse_args()
    config = json.loads((PAD_DIR / "train_config.json").read_text())
    data = PAD_DIR / "pad.yaml"

    for model_name in args.models:
        tag = MODEL_NAMES[model_name]
        candidate = args.weights / model_name
        weights = candidate if candidate.exists() else model_name
        print(f"Training {model_name} with {weights}")
        model = YOLO(str(weights))
        model.train(
            data=str(data),
            project=str(PAD_DIR / "runs"),
            name=f"pad_{tag}",
            exist_ok=True,
            **config,
        )

        best_weights = PAD_DIR / "runs" / f"pad_{tag}" / "weights" / "best.pt"
        best_model = YOLO(str(best_weights))
        test_metrics = best_model.val(
            data=str(data),
            split="test",
            project=str(PAD_DIR / "runs" / f"pad_{tag}"),
            name="test",
            imgsz=config["imgsz"],
            batch=config["batch"],
            workers=config["workers"],
            device=config["device"],
            plots=True,
        )
        result = {
            "model": model_name,
            "weights": str(best_weights),
            "config": config,
            "test": metrics_dict(test_metrics),
        }
        (best_weights.parent.parent / "test_metrics.json").write_text(
            json.dumps(result, indent=2) + "\n"
        )
        print(json.dumps(result["test"], indent=2))


if __name__ == "__main__":
    main()
