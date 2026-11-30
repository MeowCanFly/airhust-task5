# Pad model training

Train a three-class detector for `doubao`, `pangu` and `qianwen`. The same generated dataset and `train_config.json` are used for YOLOv8n and YOLO26n.

## Dataset

```bash
python prepare_pad_dataset.py \
  --realscene /path/to/Realscene-Yolo/realscene \
  --backgrounds /path/to/Realscene-Yolo/realscene/logo_data/backgrounds
```

The generator creates 1,320 training images, 330 validation images and 330 test images. Every split has balanced classes and empty-floor negatives. `preview/` contains label checks and `pad_dataset/manifest.json` records seeds, counts and a SHA-256 fingerprint.

## Training

Place `yolov8n.pt` in `weights/`, then run from this directory with the configured Ultralytics environment.

```bash
python train_compare.py --models yolov8n.pt
python train_compare.py --models yolo26n.pt
```

The second command downloads `yolo26n.pt` when it is absent from `weights/`. Both runs use 40 epochs, batch 8, 640 pixels, AdamW, seed 0 and identical remaining parameters. Test metrics are written to `runs/pad_<version>/test_metrics.json`.

## Export and benchmark

```bash
python export_compare.py --models v8n 26n
python benchmark_compare.py runs/pad_26n/weights/best.onnx --images benchmark_samples
python predict_compare.py runs/pad_26n/weights/best.onnx --images benchmark_samples
```

The completed comparison is in [model-comparison.md](model-comparison.md). YOLO26n ONNX is the current deployment candidate, with YOLOv8n retained as a fallback.

Generated datasets, previews, pretrained weights, runs and other exported models are ignored by Git. The validated YOLO26n ONNX is tracked as the release artifact, with its hash and metrics documented in `models/README.md`.
