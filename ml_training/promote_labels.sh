#!/usr/bin/env bash
# promote_labels.sh — Copy manually annotated images from unlabeled/ into the dataset.
# Run this after labeling images with labelImg.

set -e
REPO="/home/ataub/Repos/aic_v2"
UNLABELED="$REPO/ml_training/raw_images/unlabeled"
IMG_OUT="$REPO/ml_training/dataset/images"
LBL_OUT="$REPO/ml_training/dataset/labels"

N=0
for lbl in "$UNLABELED"/*.txt; do
    [[ "$lbl" == *classes.txt ]] && continue
    [[ ! -f "$lbl" ]] && continue
    stem="${lbl%.txt}"
    img="${stem}.png"
    if [[ ! -f "$img" ]]; then
        echo "WARNING: no image for $lbl — skipping"
        continue
    fi
    cp "$img" "$IMG_OUT/"
    cp "$lbl" "$LBL_OUT/"
    echo "  promoted: $(basename "$stem")"
    N=$(( N + 1 ))
done

TOTAL=$(ls "$LBL_OUT"/*.txt 2>/dev/null | wc -l)
echo ""
echo "Promoted $N images. Dataset total: $TOTAL labeled images."
if [ "$TOTAL" -lt 50 ]; then
    echo "Need $(( 50 - TOTAL )) more before training."
else
    echo "Ready to train: python3 $REPO/ml_training/train_sfp_detector.py"
fi
