#!/bin/bash
# Quick dry-run to verify seed_sweep.py config is correct before live sweep
set -e
pixi run python seed_sweep.py \
  --policy ant_policy_node.ANT \
  --seeds 1 \
  --dry-run \
  --output /tmp/smoke_dry.csv
echo "Dry-run passed. Check commands above look correct."
echo "Expected: EVAL_LAUNCH_PREFIX includes 'pixi run'"
echo "Expected: EVAL_STARTUP_WAIT=15"
