#!/usr/bin/env bash
# Collect debug images from the latest sim run into a dated archive.
# Images are renamed with a RUN_TAG prefix so each run produces unique
# dataset entries (the sim always writes the same filenames).
#
# Usage: bash ml_training/collect_images.sh [RUN_TAG]

set -e

SRC="/home/ataub/aic_results/debug_images"
ARCHIVE_BASE="/home/ataub/Repos/aic_v2/ml_training/raw_images/runs"
TAG="${1:-$(date +%Y%m%d_%H%M%S)}"
DEST="${ARCHIVE_BASE}/${TAG}"

mkdir -p "$DEST"

N=$(ls "$SRC"/*.png 2>/dev/null | wc -l)
if [ "$N" -eq 0 ]; then
    echo "No images found in $SRC"
    exit 1
fi

# Rename with run-tag prefix so every run produces unique dataset stems
for img in "$SRC"/*.png; do
    base=$(basename "$img")
    cp "$img" "$DEST/${TAG}_${base}"
done
echo "Archived $N images → $DEST"

# Auto-label from the prefixed archive (not raw debug_images/) so stems are unique
cd /home/ataub/Repos/aic_v2
python3 ml_training/prepare_dataset.py --debug-img-dir "$DEST"

# Clear debug_images/ so the next run starts with a clean slate
rm -f "$SRC"/*.png 2>/dev/null || true
