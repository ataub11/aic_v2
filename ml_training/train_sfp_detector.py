#!/usr/bin/env python3
"""
train_sfp_detector.py — Fine-tune YOLOv8n on the SFP cage dataset and export ONNX.

Prerequisites:
    pip install ultralytics onnxruntime

Workflow:
    1. python3 ml_training/prepare_dataset.py        # build dataset from debug images
    2. python3 ml_training/train_sfp_detector.py     # train + export
    3. cp ml_training/runs/sfp_v1/weights/best.onnx  \\
          ant_policy_node/ant_policy_node/sfp_detector.onnx
    4. bash submit.sh <tag> --skip-verify            # rebuild + push Docker image

The ONNX model is automatically picked up by vision_utils._detect_sfp_onnx()
at runtime (no code change needed after step 3).
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(Path(__file__).parent / "sfp_dataset.yaml"))
    ap.add_argument("--epochs", type=int, default=150)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=4)
    ap.add_argument("--name", default="sfp_v1")
    ap.add_argument("--project", default=str(Path(__file__).parent / "runs"))
    args = ap.parse_args()

    try:
        from ultralytics import YOLO  # type: ignore[import]
    except ImportError:
        print("ERROR: ultralytics not installed. Run:  pip install ultralytics")
        raise SystemExit(1)

    model = YOLO("yolov8n.pt")
    results = model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        name=args.name,
        project=args.project,
        augment=True,
        degrees=15.0,       # rotation augmentation (NIC card can be slightly tilted)
        fliplr=0.5,         # horizontal flip
        flipud=0.0,         # no vertical flip (up is always up)
        hsv_h=0.02,         # hue jitter (sim has consistent lighting but small variance)
        hsv_s=0.4,          # saturation jitter
        hsv_v=0.3,          # brightness jitter
        scale=0.3,          # scale augmentation (working distance varies 150-350mm)
        translate=0.1,
        mosaic=0.0,         # disable mosaic (too few images)
        mixup=0.0,
        copy_paste=0.0,
        patience=30,        # early stop if no improvement after 30 epochs
        device="cpu",       # GPU auto-detected if available
        workers=2,
        verbose=True,
    )

    # Export best checkpoint to ONNX
    best_pt = Path(args.project) / args.name / "weights" / "best.pt"
    if not best_pt.exists():
        print(f"ERROR: best.pt not found at {best_pt}")
        raise SystemExit(1)

    best_model = YOLO(str(best_pt))
    best_model.export(
        format="onnx",
        imgsz=args.imgsz,
        simplify=True,
        opset=12,
    )

    onnx_path = best_pt.with_suffix(".onnx")
    dest = Path(__file__).parent.parent / "ant_policy_node" / "ant_policy_node" / "sfp_detector.onnx"
    shutil.copy(onnx_path, dest)
    print(f"\nONNX model deployed to: {dest}")
    print("Rebuild Docker image to bake it in:  bash submit.sh <tag> --skip-verify")

    # Print model size for Docker image budget check
    size_mb = dest.stat().st_size / 1024 / 1024
    print(f"Model size: {size_mb:.2f} MB  {'OK' if size_mb < 10 else 'WARNING: large'}")


if __name__ == "__main__":
    main()
