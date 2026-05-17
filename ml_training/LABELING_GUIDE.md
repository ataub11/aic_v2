# SFP Detector — Manual Labeling Guide

## What to label

**One class only: `sfp_cage` (class 0)**

Draw a tight bounding box around the **blue SFP cage housing** on the NIC card.
- Include the full blue housing rectangle
- Do NOT include the arm, plug, cables, or chassis frame
- In frontal (`center_center`) images the cage is the blue rectangular slot visible on the card face

## Which images need manual labels

After each sim run, `collect_images.sh` stages frontal-camera images here:

```
ml_training/raw_images/unlabeled/
```

Auto-labeling works for oblique `center` camera images (blue cage visible).
Frontal `center_center` images have no detectable blue cage — these need manual labels.

## Recommended tool: labelImg

```bash
pip install labelImg
labelImg ml_training/raw_images/unlabeled ml_training/raw_images/unlabeled/classes.txt
```

Create `ml_training/raw_images/unlabeled/classes.txt` containing:
```
sfp_cage
```

In labelImg:
1. Open the unlabeled directory
2. Switch format to **YOLO** (top menu → Change Save Format → YOLO)
3. For each image: draw a box around the blue cage, label it `sfp_cage`, save
4. The `.txt` files appear alongside each `.png`

## After labeling

Move labeled images + annotation files into the dataset:

```bash
# For each labeled image:
cp ml_training/raw_images/unlabeled/IMAGENAME.png  ml_training/dataset/images/
cp ml_training/raw_images/unlabeled/IMAGENAME.txt  ml_training/dataset/labels/
```

Or run the batch copy:

```bash
for f in ml_training/raw_images/unlabeled/*.txt; do
    stem="${f%.txt}"
    cp "${stem}.png" ml_training/dataset/images/
    cp "${f}"        ml_training/dataset/labels/
done
```

## Training threshold

Target **≥ 50 labeled images** before running `train_sfp_detector.py`.
With fewer images the YOLOv8n model will overfit badly.

Current count:
```bash
ls ml_training/dataset/labels/ | wc -l
```

## Running training

```bash
python3 ml_training/prepare_dataset.py   # refresh auto-labels
python3 ml_training/train_sfp_detector.py
# ONNX model is automatically copied to ant_policy_node/ant_policy_node/sfp_detector.onnx
```
