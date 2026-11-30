#!/usr/bin/env python3
"""Build a balanced three-class pad dataset with Realscene augmentation."""

import argparse
import hashlib
import json
import random
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from PIL import Image


PAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = PAD_DIR.parents[3]
CLASSES = ["doubao", "pangu", "qianwen"]
SPLITS = {
    "train": {"per_class": 400, "negatives": 120, "seed": 4200},
    "val": {"per_class": 100, "negatives": 30, "seed": 4300},
    "test": {"per_class": 100, "negatives": 30, "seed": 4400},
}


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--realscene", type=Path, required=True,
                        help="Directory containing Realscene's realscene.py")
    parser.add_argument("--backgrounds", type=Path, required=True,
                        help="Directory containing empty Gazebo floor images")
    parser.add_argument("--output", type=Path, default=PAD_DIR / "pad_dataset")
    parser.add_argument("--preview", type=Path, default=PAD_DIR / "preview")
    return parser.parse_args()


def import_realscene(directory):
    sys.path.insert(0, str(directory))
    import realscene

    return realscene


def stage_target_assets():
    staging = PAD_DIR / ".assets"
    for class_id, label in enumerate(CLASSES):
        source = (
            REPO_ROOT / "src" / "airhust_complete_mission" / "models"
            / f"pad_{label}" / "materials" / "textures" / f"pad_{label}.png"
        )
        destination = staging / label / f"{label}.png"
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
    return staging


def configure_realscene(realscene, backgrounds, assets):
    realscene.REAL_IMAGES_DIR = backgrounds
    realscene.CLASSES = CLASSES
    realscene.class_names = CLASSES
    realscene.NUM_TARGETS_PER_IMAGE = 1
    realscene.MIN_TARGET_RATIO = 0.10
    realscene.MAX_TARGET_RATIO = 0.60
    realscene.APPLY_GEOMETRIC_AUG = False
    realscene.APPLY_INK_REFLECTION = False

    original_augmentation = realscene.apply_augmentation

    def rotate_for_camera_yaw(target_tuple):
        target, class_id, original_idx, target_type = original_augmentation(target_tuple)
        # Realscene already covers +/-45 degrees. This extends the total
        # rotation to the full circle for arbitrary downward-camera yaw.
        target = target.rotate(
            random.uniform(-135, 135),
            resample=Image.BICUBIC,
            expand=True,
        ).convert("RGBA")
        return target, class_id, original_idx, target_type

    realscene.apply_augmentation = rotate_for_camera_yaw
    realscene.ORIGINAL_TARGET_DIR = assets


def validate_label(path, expected_class):
    fields = path.read_text().split()
    if len(fields) != 5 or int(fields[0]) != expected_class:
        raise ValueError(f"Invalid class label: {path}")
    x, y, width, height = map(float, fields[1:])
    if not (
        0 <= x - width / 2 < x + width / 2 <= 1
        and 0 <= y - height / 2 < y + height / 2 <= 1
    ):
        raise ValueError(f"Label outside image bounds: {path}")


def draw_preview(image_path, label_path, label):
    image = cv2.imread(str(image_path))
    height, width = image.shape[:2]
    if label_path.exists() and label_path.stat().st_size:
        _, x, y, box_width, box_height = label_path.read_text().split()
        x, y, box_width, box_height = map(float, (x, y, box_width, box_height))
        x1 = int((x - box_width / 2) * width)
        y1 = int((y - box_height / 2) * height)
        x2 = int((x + box_width / 2) * width)
        y2 = int((y + box_height / 2) * height)
        cv2.rectangle(image, (x1, y1), (x2, y2), (40, 220, 40), 3)
    cv2.putText(image, label, (20, 42), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
    return image


def main():
    args = parse_args()
    if args.output.exists():
        raise SystemExit(f"Dataset already exists: {args.output}")

    realscene = import_realscene(args.realscene.resolve())
    backgrounds = args.backgrounds.resolve()
    assets = stage_target_assets()
    configure_realscene(realscene, backgrounds, assets)
    args.preview.mkdir(parents=True, exist_ok=True)

    seen = set()
    manifest = {"classes": CLASSES, "splits": {}, "image_size": [640, 480]}
    fingerprint = hashlib.sha256()

    with TemporaryDirectory(prefix=".pad_build_", dir=PAD_DIR) as temporary:
        staging = Path(temporary) / args.output.name
        for split_index, (split_name, config) in enumerate(SPLITS.items()):
            split = staging / split_name
            images = split / "images"
            labels = split / "labels"
            images.mkdir(parents=True)
            labels.mkdir()
            preview_tiles = []

            for class_id, label in enumerate(CLASSES):
                seed = config["seed"] + class_id * 100
                random.seed(seed)
                np.random.seed(seed)
                realscene.ORIGINAL_TARGET_DIR = assets / label
                realscene.OUTPUT_DIR = Path(temporary) / f"{split_name}_{label}"
                realscene.NUM_ROUNDS = config["per_class"]
                realscene.main(epochs=1)

                for index in range(config["per_class"]):
                    image_source = realscene.OUTPUT_DIR / f"E0_R{index}.jpg"
                    label_source = image_source.with_suffix(".txt")
                    image_name = f"{label}_{index:04}.jpg"
                    validate_label(label_source, class_id)
                    shutil.copyfile(image_source, images / image_name)
                    shutil.copyfile(label_source, labels / f"{label}_{index:04}.txt")
                    if index == 0:
                        preview_tiles.append(draw_preview(
                            images / image_name,
                            labels / f"{label}_{index:04}.txt",
                            label,
                        ))

            background_paths = sorted(
                path for path in backgrounds.iterdir()
                if path.is_file() and path.suffix.lower() in realscene.IMAGE_SUFFIXES
            )
            negative_seed = config["seed"] + 900
            random.seed(negative_seed)
            rng = np.random.default_rng(negative_seed)
            for index in range(config["negatives"]):
                base = np.asarray(realscene.random_crop(random.choice(background_paths)))
                noise = rng.normal(0, rng.uniform(1, 3), base.shape[:2])
                image = Image.fromarray(np.clip(base + noise[..., None], 0, 255).astype(np.uint8))
                image_name = f"empty_{index:04}.jpg"
                image.save(images / image_name, quality=95)
                (labels / f"empty_{index:04}.txt").touch()
                if index == 0:
                    preview_tiles.append(draw_preview(
                        images / image_name,
                        labels / image_name.replace(".jpg", ".txt"),
                        "empty",
                    ))

            split_files = sorted(images.glob("*.jpg")) + sorted(labels.glob("*.txt"))
            for path in split_files:
                relative = str(path.relative_to(staging)).encode("utf-8")
                contents = path.read_bytes()
                fingerprint.update(relative)
                fingerprint.update(contents)
                if path.suffix == ".jpg":
                    with Image.open(path) as image:
                        if image.size != tuple(manifest["image_size"]):
                            raise ValueError(f"Unexpected image size: {path}")
                        digest = hashlib.sha256(image.tobytes()).digest()
                    if digest in seen:
                        raise ValueError(f"Duplicate image: {path}")
                    seen.add(digest)

            manifest["splits"][split_name] = {
                "per_class": config["per_class"],
                "negatives": config["negatives"],
                "seed": config["seed"],
                "images": len(list(images.glob("*.jpg"))),
            }
            cv2.imwrite(str(args.preview / f"{split_name}.jpg"), np.concatenate(preview_tiles, axis=1))

        manifest["sha256"] = fingerprint.hexdigest()
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        staging.rename(args.output)

    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
