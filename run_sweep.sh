#!/bin/bash
# run_sweep.sh — convenience wrapper for seed_sweep.py
# Usage: ./run_sweep.sh <N_seeds> <output_name> [--ground-truth]
# Example: ./run_sweep.sh 5 ant_baseline_5seed
set -e

SEEDS="${1:?Usage: $0 <N_seeds> <output_name> [--ground-truth]}"
OUTPUT_NAME="${2:?Usage: $0 <N_seeds> <output_name> [--ground-truth]}"
OPTIONAL_GT="${3:-}"

OUTPUT_CSV="day3_outputs/${OUTPUT_NAME}.csv"
DECISION_FILE="day3_outputs/ship_decision.txt"

echo "=== run_sweep.sh ==="
echo "  Seeds:   ${SEEDS}"
echo "  Output:  ${OUTPUT_CSV}"
echo "  GT flag: ${OPTIONAL_GT:-<none>}"
echo ""

# Run the sweep; tee output so we can grep the ship-decision metric
SWEEP_OUTPUT=$(pixi run python seed_sweep.py \
  --policy ant_policy_node.ANT \
  --seeds "${SEEDS}" \
  --output "${OUTPUT_CSV}" \
  ${OPTIONAL_GT} 2>&1 | tee /dev/stderr)

# Extract the "mean - SE" line from sweep output
MEAN_MINUS_SE_LINE=$(echo "${SWEEP_OUTPUT}" | grep "mean - SE" || true)

if [[ -n "${MEAN_MINUS_SE_LINE}" ]]; then
  TIMESTAMP=$(date "+%Y-%m-%d %H:%M PST")
  echo "" >> "${DECISION_FILE}"
  echo "# Sweep completed: ${TIMESTAMP}" >> "${DECISION_FILE}"
  echo "# Output: ${OUTPUT_CSV}  (seeds=${SEEDS})" >> "${DECISION_FILE}"
  echo "${MEAN_MINUS_SE_LINE}" >> "${DECISION_FILE}"
  echo ""
  echo ">>> Appended to ${DECISION_FILE}:"
  echo "    ${MEAN_MINUS_SE_LINE}"
else
  echo "WARNING: Could not extract 'mean - SE' line from sweep output." >&2
  echo "  Check ${OUTPUT_CSV} manually and update ${DECISION_FILE} by hand." >&2
fi

echo ""
echo "============================================================"
echo "NEXT STEP: TL + Oversight compare to yesterday.mean before pinging token-holder"
echo "============================================================"
