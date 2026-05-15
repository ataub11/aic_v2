#!/usr/bin/env python3
"""
prepare_dataset.py — Build a YOLO-format SFP detector training dataset.

Scans /home/ataub/aic_results/debug_images/ for raw SFP prepass images,
applies the blue-cage color detector as a pseudo-labeler, and writes
YOLO-format .txt annotation files alongside the images.

Outputs:
    ml_training/dataset/images/   — PNG images (640×640 letterboxed)
    ml_training/dataset/labels/   — YOLO txt (class x_c y_c w h, normalised)
    ml_training/sfp_dataset.yaml  — dataset config for ultralytics

Usage:
    python3 ml_training/prepare_dataset.py [--debug-img-dir PATH] [--out-dir PATH]
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Blue cage detector (mirrors vision_utils._detect_sfp_cage_blue)
# ---------------------------------------------------------------------------
_SFP_CAGE_BOX_PX = 130   # half-width of pseudo-label bounding box (pixels)
_SFP_CAGE_BOX_PY = 50    # half-height


def _blue_cage_detect(img: np.ndarray) -> tuple[int, int, int, int] | None:
    """Return (cx, cy, bw, bh) of the SFP cage, or None.

    Mirrors production vision_utils._detect_sfp_cage_blue with identical
    thresholds so the training labels match what the model will need to detect.
    """
    h, w = img.shape[:2]
    # Match _detect_sfp's _UPPER_REGION_Y (0.55 * h) and _EDGE_MARGIN_X (0.12 * w)
    upper_y = int(0.55 * h)
    margin_x = int(0.12 * w)

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    raw_mask = cv2.inRange(hsv, (82, 60, 80), (138, 255, 255))
    raw_mask[upper_y:, :] = 0
    raw_mask[:, :margin_x] = 0
    raw_mask[:, w - margin_x:] = 0

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    closed = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel)

    cnts, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_cnt, best_score = None, -1.0
    for c in cnts:
        area = cv2.contourArea(c)
        # Min 800 px² — real cage measured at 3512 px²
        if area < 800 or area > 20000:
            continue
        rect = cv2.minAreaRect(c)
        _, (rw, rh), _ = rect
        if rw < 1 or rh < 1:
            continue
        aspect = max(rw, rh) / min(rw, rh)
        if not (1.8 <= aspect <= 4.5):
            continue
        # Require ≥15% genuine blue fill in the bounding box
        bx, by, bw_c, bh_c = cv2.boundingRect(c)
        roi = raw_mask[by : by + bh_c, bx : bx + bw_c]
        fill = roi.sum() / (255.0 * max(bw_c * bh_c, 1))
        if fill < 0.15:
            continue
        score = area / (1.0 + abs(aspect - 2.8))
        if score > best_score:
            best_score = score
            best_cnt = c

    if best_cnt is None:
        return None

    bx, by, bw_c, bh_c = cv2.boundingRect(best_cnt)
    roi_raw = raw_mask[by : by + bh_c, bx : bx + bw_c]
    ys, xs = np.where(roi_raw > 0)
    if len(xs) < 10:
        return None
    cx = int(xs.mean()) + bx
    cy = int(ys.mean()) + by
    # Bounding box with 20 px margin for the label
    return (cx, cy, bw_c + 20, bh_c + 20)


def _letterbox(img: np.ndarray, size: int = 640) -> np.ndarray:
    """Resize to size×size with letterbox padding (no crop distortion)."""
    h, w = img.shape[:2]
    scale = size / max(h, w)
    new_w, new_h = int(w * scale), int(h * scale)
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    pad_x = (size - new_w) // 2
    pad_y = (size - new_h) // 2
    canvas[pad_y : pad_y + new_h, pad_x : pad_x + new_w] = resized
    return canvas, scale, pad_x, pad_y


def _yolo_label(cx: int, cy: int, bw: int, bh: int, img_w: int, img_h: int) -> str:
    xc = cx / img_w
    yc = cy / img_h
    w = min(bw / img_w, 1.0)
    h = min(bh / img_h, 1.0)
    return f"0 {xc:.6f} {yc:.6f} {w:.6f} {h:.6f}\n"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--debug-img-dir", default="/home/ataub/aic_results/debug_images")
    ap.add_argument("--out-dir", default=str(Path(__file__).parent / "dataset"))
    args = ap.parse_args()

    src = Path(args.debug_img_dir)
    out = Path(args.out_dir)
    img_dir = out / "images"
    lbl_dir = out / "labels"
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)

    # Find all SFP raw images (exclude SC, left/right arm views)
    raws = sorted(src.glob("*_sfp_*_1_raw.png"))
    # Only process images where the NIC card is likely visible (not arm views)
    # Heuristic: skip "left" and "right" suffix views which tend to show the arm
    raws = [p for p in raws if "sfp_left" not in p.name and "sfp_right" not in p.name]

    n_labeled, n_skipped = 0, 0
    for raw_path in raws:
        img = cv2.imread(str(raw_path))
        if img is None:
            continue

        det = _blue_cage_detect(img)
        if det is None:
            print(f"  SKIP (no blue cage): {raw_path.name}")
            n_skipped += 1
            continue

        cx, cy, bw, bh = det
        h, w = img.shape[:2]

        # Letterbox to 640×640
        lb_img, scale, pad_x, pad_y = _letterbox(img, 640)

        # Transform annotation coords into letterboxed space
        lx = int(cx * scale + pad_x)
        ly = int(cy * scale + pad_y)
        lw = int(bw * scale)
        lh = int(bh * scale)

        stem = raw_path.stem
        cv2.imwrite(str(img_dir / f"{stem}.png"), lb_img)

        with open(lbl_dir / f"{stem}.txt", "w") as f:
            f.write(_yolo_label(lx, ly, lw, lh, 640, 640))

        print(f"  OK  ({cx},{cy}) bw={bw} bh={bh}: {raw_path.name}")
        n_labeled += 1

    # Write dataset YAML
    yaml_path = Path(__file__).parent / "sfp_dataset.yaml"
    yaml_path.write_text(
        f"path: {out.resolve()}\n"
        "train: images\n"
        "val: images\n"
        "nc: 1\n"
        "names: ['sfp_cage']\n"
    )
    print(f"\nDataset: {n_labeled} labeled, {n_skipped} skipped")
    print(f"Config:  {yaml_path}")
    print(f"Images:  {img_dir}")


if __name__ == "__main__":
    main()
