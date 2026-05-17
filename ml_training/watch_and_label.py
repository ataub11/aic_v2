#!/usr/bin/env python3
"""
watch_and_label.py — Poll debug_images/ for new SFP raw images, auto-label
them, and promote to the training dataset.

Handles two image types:
  - Oblique (center cam): blue-cage HSV detector → auto YOLO label
  - Frontal (center_center cam): green LED detector → auto YOLO label

Runs until killed. Safe to restart — tracks already-processed images via
the dataset labels/ directory.

Usage:
    python3 ml_training/watch_and_label.py [--poll 15]
"""
from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

# ── Paths ────────────────────────────────────────────────────────────────────
REPO         = Path(__file__).parent.parent
DEBUG_DIR    = Path("/home/ataub/aic_results/debug_images")
DATASET_IMG  = REPO / "ml_training" / "dataset" / "images"
DATASET_LBL  = REPO / "ml_training" / "dataset" / "labels"
UNLABELED    = REPO / "ml_training" / "raw_images" / "unlabeled"
RUNS_ARCHIVE = REPO / "ml_training" / "raw_images" / "runs"

for d in (DATASET_IMG, DATASET_LBL, UNLABELED, RUNS_ARCHIVE):
    d.mkdir(parents=True, exist_ok=True)


# ── Blue-cage detector (oblique center cam) ──────────────────────────────────
def _detect_blue_cage(img: np.ndarray) -> tuple[int, int, int, int] | None:
    h, w = img.shape[:2]
    upper_y  = int(0.55 * h)
    margin_x = int(0.12 * w)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    raw = cv2.inRange(hsv, (82, 60, 80), (138, 255, 255))
    raw[upper_y:, :] = 0
    raw[:, :margin_x] = 0
    raw[:, w - margin_x:] = 0
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    closed = cv2.morphologyEx(raw, cv2.MORPH_CLOSE, kernel)
    cnts, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_cnt, best_score = None, -1.0
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 800 or area > 20000:
            continue
        rect = cv2.minAreaRect(c)
        _, (rw, rh), _ = rect
        if rw < 1 or rh < 1:
            continue
        aspect = max(rw, rh) / min(rw, rh)
        if not (1.8 <= aspect <= 4.5):
            continue
        bx, by, bw_c, bh_c = cv2.boundingRect(c)
        roi = raw[by: by + bh_c, bx: bx + bw_c]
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
    roi_raw = raw[by: by + bh_c, bx: bx + bw_c]
    ys, xs = np.where(roi_raw > 0)
    if len(xs) < 10:
        return None
    cx = int(xs.mean()) + bx
    cy = int(ys.mean()) + by
    return (cx, cy, bw_c + 20, bh_c + 20)


# ── Green-LED detector (frontal center_center cam) ───────────────────────────
def _detect_green_leds(img: np.ndarray) -> tuple[int, int, int, int] | None:
    """
    Find the SFP cage bounding box in a frontal-view image by detecting
    the green indicator LEDs on the NIC card ports.
    Returns (x1, y1, x2, y2) cage box, or None.
    """
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (30, 30, 40), (95, 255, 255))
    cnts, _ = cv2.findContours(green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for c in cnts:
        area = cv2.contourArea(c)
        if 20 < area < 8000:
            bx, by, bw_c, bh_c = cv2.boundingRect(c)
            candidates.append((bx, by, bx + bw_c, by + bh_c))
    if not candidates:
        return None
    x1 = max(0,  min(p[0] for p in candidates) - 90)
    y1 = max(0,  min(p[1] for p in candidates) - 25)
    x2 = min(w,  max(p[2] for p in candidates) + 90)
    y2 = min(h,  max(p[3] for p in candidates) + 25)
    # Sanity: box must have reasonable size
    if (x2 - x1) < 30 or (y2 - y1) < 10:
        return None
    return (x1, y1, x2, y2)


# ── Letterbox ────────────────────────────────────────────────────────────────
def _letterbox(img: np.ndarray, size: int = 640):
    h, w = img.shape[:2]
    scale = size / max(h, w)
    nw, nh = int(w * scale), int(h * scale)
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas[py: py + nh, px: px + nw] = resized
    return canvas, scale, px, py


def _yolo(cx, cy, bw, bh, W=640, H=640) -> str:
    return f"0 {cx/W:.6f} {cy/H:.6f} {min(bw/W,1.):.6f} {min(bh/H,1.):.6f}\n"


# ── Per-image processing ─────────────────────────────────────────────────────
def process_image(path: Path) -> str:
    """Label one raw image. Returns status string."""
    img = cv2.imread(str(path))
    if img is None:
        return "ERR (unreadable)"

    stem = path.stem
    is_frontal = "center_center" in path.name

    lb_img, scale, px, py = _letterbox(img)

    if is_frontal:
        det = _detect_green_leds(img)
        if det is None:
            # Stage for manual labeling
            dest = UNLABELED / path.name
            if not dest.exists():
                cv2.imwrite(str(dest), lb_img)
            return "STAGED (no green LED — needs manual label)"
        x1, y1, x2, y2 = det
        # Transform to letterboxed coords
        lx1 = int(x1 * scale + px)
        ly1 = int(y1 * scale + py)
        lx2 = int(x2 * scale + px)
        ly2 = int(y2 * scale + py)
        lcx = (lx1 + lx2) / 2
        lcy = (ly1 + ly2) / 2
        lbw = lx2 - lx1
        lbh = ly2 - ly1
        label = _yolo(lcx, lcy, lbw, lbh)
        method = "green-LED"
    else:
        det = _detect_blue_cage(img)
        if det is None:
            return "SKIP (no blue cage)"
        cx, cy, bw, bh = det
        lx = int(cx * scale + px)
        ly = int(cy * scale + py)
        lw = int(bw * scale)
        lh = int(bh * scale)
        label = _yolo(lx, ly, lw, lh)
        method = "blue-cage"

    cv2.imwrite(str(DATASET_IMG / f"{stem}.png"), lb_img)
    (DATASET_LBL / f"{stem}.txt").write_text(label)
    return f"LABELED ({method})  → {label.strip()}"


# ── Already-seen set ─────────────────────────────────────────────────────────
def already_labeled() -> set[str]:
    return {p.stem for p in DATASET_LBL.glob("*.txt")}


def already_staged() -> set[str]:
    return {p.stem for p in UNLABELED.glob("*.png")}


# ── Main loop ────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poll", type=int, default=15,
                    help="Seconds between directory scans (default 15)")
    args = ap.parse_args()

    print(f"Watching {DEBUG_DIR}  (poll every {args.poll}s)")
    print(f"Dataset: {DATASET_LBL}  ({len(already_labeled())} labeled so far)")
    print("Press Ctrl-C to stop.\n", flush=True)

    seen: set[str] = already_labeled() | already_staged()

    while True:
        # Find candidate raw images: SFP prepass, not arm views
        candidates = sorted(DEBUG_DIR.glob("*_sfp_*_1_raw.png"))
        candidates = [
            p for p in candidates
            if "sfp_left" not in p.name
            and "sfp_right" not in p.name
            and "label_check" not in p.name
            and "verify_" not in p.name
        ]

        new = [p for p in candidates if p.stem not in seen]
        if new:
            print(f"[{time.strftime('%H:%M:%S')}] {len(new)} new image(s):", flush=True)
            for path in new:
                status = process_image(path)
                seen.add(path.stem)
                tag = "center_center" if "center_center" in path.name else "center"
                print(f"  {path.name} [{tag}]  →  {status}", flush=True)

            n_labeled = len(already_labeled())
            print(f"  Dataset total: {n_labeled} labeled images "
                  f"({'READY TO TRAIN' if n_labeled >= 50 else f'{50-n_labeled} more needed'})\n",
                  flush=True)

        time.sleep(args.poll)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        n = len(already_labeled())
        print(f"\nStopped. Dataset: {n} labeled images.", flush=True)
        sys.exit(0)
