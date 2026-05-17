#!/usr/bin/env python3
"""
validate_scoring_yaml.py — Standalone scoring.yaml schema validator.

Usage:
    python validate_scoring_yaml.py <path/to/scoring.yaml>

Checks:
    1. Exactly 3 trials are present.
    2. All expected fields (tier1, tier2_smooth, tier2_duration,
       tier2_efficiency, tier2_penalty, tier3, total) are non-None.
    3. Recomputed per-trial total (tier1 + tier2_score + tier3) matches the
       YAML top-level `total:` field within a small tolerance.

Exits with code 0 on PASS, 1 on FAIL.
"""

import sys
import yaml
from pathlib import Path

# Import parse_scoring_yaml from the harness so we share one source of truth.
from seed_sweep import parse_scoring_yaml

EXPECTED_FIELDS = [
    "tier1",
    "tier2_smooth",
    "tier2_duration",
    "tier2_efficiency",
    "tier2_penalty",
    "tier3",
    "total",
]

# Tolerance for float comparisons (scoring values should be integers but allow
# for minor floating-point drift).
TOTAL_TOLERANCE = 1e-6


def validate(yaml_path: Path) -> tuple[bool, list[str]]:
    """
    Validate a scoring.yaml file.

    Returns (passed: bool, messages: list[str]).
    messages contains details about any failures (or confirmation of PASS).
    """
    failures = []
    notes = []

    # ── Load raw YAML for the top-level `total:` field ────────────────────────
    try:
        with open(yaml_path) as f:
            raw = yaml.safe_load(f)
    except Exception as e:
        return False, [f"FAIL: Could not parse YAML: {e}"]

    yaml_toplevel_total = raw.get("total")

    # ── Parse trials via shared harness function ───────────────────────────────
    try:
        rows = parse_scoring_yaml(yaml_path)
    except Exception as e:
        return False, [f"FAIL: parse_scoring_yaml raised: {e}"]

    # ── Check 1: Exactly 3 trials ──────────────────────────────────────────────
    n_trials = len(rows)
    if n_trials == 3:
        notes.append(f"  [OK] trial count = {n_trials}")
    else:
        failures.append(
            f"  [FAIL] Expected 3 trials, found {n_trials}"
        )

    # ── Check 2: All expected fields are non-None ──────────────────────────────
    for i, row in enumerate(rows, start=1):
        trial_label = row.get("trial_name", f"trial_{i}")
        for field in EXPECTED_FIELDS:
            val = row.get(field)
            if val is None:
                failures.append(
                    f"  [FAIL] {trial_label}: field '{field}' is None"
                )
            else:
                notes.append(
                    f"  [OK]   {trial_label}: {field} = {val}"
                )

    # ── Check 3: Recomputed total matches top-level `total:` ──────────────────
    # parse_scoring_yaml sets row["total"] = t1_score + t2_score + t3_score.
    # We compare the sum of per-trial totals against the YAML top-level total.
    if rows and yaml_toplevel_total is not None:
        recomputed_sum = sum(row["total"] for row in rows)
        yaml_total = float(yaml_toplevel_total)
        diff = abs(recomputed_sum - yaml_total)
        if diff <= TOTAL_TOLERANCE:
            notes.append(
                f"  [OK] top-level total matches recomputed sum "
                f"({yaml_total:.6f} == {recomputed_sum:.6f})"
            )
        else:
            failures.append(
                f"  [FAIL] top-level total mismatch: "
                f"YAML says {yaml_total:.6f}, "
                f"recomputed sum of trial totals = {recomputed_sum:.6f} "
                f"(diff={diff:.6f})"
            )
    elif yaml_toplevel_total is None:
        failures.append(
            "  [FAIL] YAML has no top-level `total:` field"
        )

    passed = len(failures) == 0
    messages = notes + failures
    return passed, messages


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {sys.argv[0]} <path/to/scoring.yaml>", file=sys.stderr)
        sys.exit(1)

    yaml_path = Path(sys.argv[1])
    if not yaml_path.exists():
        print(f"ERROR: File not found: {yaml_path}", file=sys.stderr)
        sys.exit(1)

    passed, messages = validate(yaml_path)

    print(f"Validating: {yaml_path}")
    for msg in messages:
        print(msg)
    print()

    if passed:
        print("RESULT: PASS")
        sys.exit(0)
    else:
        print("RESULT: FAIL")
        sys.exit(1)


if __name__ == "__main__":
    main()
