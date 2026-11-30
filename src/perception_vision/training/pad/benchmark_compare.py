#!/usr/bin/env python3
"""Benchmark trained pad weights through the Ultralytics CPU inference path."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from ultralytics import YOLO


PAD_DIR = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("weights", type=Path)
    parser.add_argument("--images", type=Path, required=True,
                        help="Directory containing representative pad images")
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--iterations", type=int, default=50)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    image_paths = sorted(
        path for path in args.images.iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    if not image_paths:
        raise ValueError(f"No images in {args.images}")

    model = YOLO(str(args.weights), task="detect")
    for index in range(args.warmup + args.iterations):
        start = time.perf_counter()
        model.predict(
            source=[str(path) for path in image_paths],
            device="cpu",
            imgsz=640,
            verbose=False,
        )
        elapsed = time.perf_counter() - start
        if index == 0:
            durations = []
        if index >= args.warmup:
            durations.append(elapsed)

    durations = np.asarray(durations)
    report = {
        "weights": str(args.weights),
        "device": "cpu",
        "batch_images": len(image_paths),
        "warmup": args.warmup,
        "iterations": args.iterations,
        "mean_ms": float(durations.mean() * 1000),
        "p50_ms": float(np.percentile(durations, 50) * 1000),
        "p95_ms": float(np.percentile(durations, 95) * 1000),
        "min_ms": float(durations.min() * 1000),
        "max_ms": float(durations.max() * 1000),
        "batch_fps": float(len(image_paths) / durations.mean()),
    }
    text = json.dumps(report, indent=2) + "\n"
    if args.output:
        args.output.write_text(text)
    print(text, end="")


if __name__ == "__main__":
    main()
