"""
seed_sweep.py — Statistical evaluation harness for AIC submission decisions.

Usage:
    python seed_sweep.py --policy <module.ClassName> --seeds <N> [options]

Examples:
    python seed_sweep.py --policy aic_example_policies.ros.ANT --seeds 20
    python seed_sweep.py --policy aic_example_policies.ros.WaveArm --seeds 5 --output wave.csv
    python seed_sweep.py --policy aic_example_policies.ros.CheatCode --seeds 10 --ground-truth
    python seed_sweep.py --policy aic_example_policies.ros.ANT --seeds 20 --dry-run

Ship decision rule (applied daily at 14:30 PST):
    SHIP if: today.mean - today.SE > yesterday.mean
    SKIP if: today.mean - today.SE <= yesterday.mean  (re-ship yesterday's tag)
    Both TL and Oversight must concur before pinging the token-holder.

Output CSV columns (one row per trial per seed, 3 rows × N seeds):
    seed, trial_num, trial_name, tier1, tier2_smooth, tier2_duration,
    tier2_efficiency, tier2_penalty, tier3, total
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import time
import yaml
from pathlib import Path


# ── Execution context ─────────────────────────────────────────────────────────
# Set to [] if ros2/pixi commands are already in PATH for the relevant process.
# The eval launch and policy node may run in different environments.
EVAL_LAUNCH_PREFIX = ["pixi", "run"]  # set to [] inside container where pixi is on PATH
POLICY_PREFIX      = ["pixi", "run"]  # policy node runs via pixi outside container

# ── Launch configuration ──────────────────────────────────────────────────────
EVAL_LAUNCH_PKG  = "aic_bringup"
EVAL_LAUNCH_FILE = "aic_gz_bringup.launch.py"  # Eng E: was aic_eval.launch.py (wrong)

POLICY_PKG  = "aic_model"
POLICY_EXEC = "aic_model"

# ── Timing ────────────────────────────────────────────────────────────────────
EVAL_STARTUP_WAIT = 15          # start policy early; aic_engine has 30s discovery window

# ── Results ───────────────────────────────────────────────────────────────────
RESULTS_BASE = Path.home() / "aic_results" / "seed_sweep"
SCORING_YAML = "scoring.yaml"


def parse_args():
    p = argparse.ArgumentParser(description="AIC seed sweep harness")
    p.add_argument("--policy", required=True,
                   help="Dotted module.ClassName of the policy to evaluate")
    p.add_argument("--seeds", type=int, required=True,
                   help="Number of seeds to sweep (seeds seed-start through seed-start+N-1)")
    p.add_argument("--seed-start", type=int, default=0,
                   help="First seed value (default: 0)")
    p.add_argument("--output", default="results.csv",
                   help="Output CSV path (default: results.csv)")
    p.add_argument("--ground-truth", action="store_true",
                   help="Pass ground_truth:=true to eval launch (for CheatCode)")
    p.add_argument("--dry-run", action="store_true",
                   help="Print commands without executing them")
    p.add_argument("--timeout", type=int, default=720,
                   help="Per-seed timeout in seconds (default: 720 = 3 trials × 180s + margin)")
    return p.parse_args()


def build_launch_cmd(ground_truth: bool) -> list[str]:
    return EVAL_LAUNCH_PREFIX + [
        "ros2", "launch", EVAL_LAUNCH_PKG, EVAL_LAUNCH_FILE,
        f"ground_truth:={'true' if ground_truth else 'false'}",
        "start_aic_engine:=true",
        "shutdown_on_aic_engine_exit:=true",  # eval stack exits after writing scoring.yaml
        "gazebo_gui:=false",
        "launch_rviz:=false",
    ]


def build_policy_cmd(policy: str, ground_truth: bool) -> list[str]:
    cmd = POLICY_PREFIX + [
        "ros2", "run", POLICY_PKG, POLICY_EXEC,
        "--ros-args",
        "-p", f"policy:={policy}",
        "-p", "use_sim_time:=true",
    ]
    if ground_truth:
        cmd += ["-p", "ground_truth:=true"]
    return cmd


def parse_scoring_yaml(yaml_path: Path) -> list[dict]:
    """Parse aic_engine scoring.yaml.

    Actual schema (from Score::serialize() in aic_engine.cpp):
        total: <float>
        trial_1:
          tier_1: {score: N, message: "..."}
          tier_2:
            score: N
            categories:
              trajectory smoothness: {score: N, message: "..."}
              trajectory efficiency: {score: N, message: "..."}
              duration:              {score: N, message: "..."}
              insertion force:       {score: N, message: "..."}
              contacts:              {score: N, message: "..."}
          tier_3: {score: N, message: "..."}
        trial_2: ...
        trial_3: ...
    """
    with open(yaml_path) as f:
        data = yaml.safe_load(f)

    rows = []
    for trial_name, trial_data in data.items():
        if trial_name == "total" or not isinstance(trial_data, dict):
            continue
        t1   = trial_data.get("tier_1", {})
        t2   = trial_data.get("tier_2", {})
        t3   = trial_data.get("tier_3", {})
        cats = t2.get("categories", {})

        t1_score = float(t1.get("score", 0))
        t2_score = float(t2.get("score", 0))
        t3_score = float(t3.get("score", 0))
        penalty  = float(cats.get("insertion force", {}).get("score", 0)) \
                 + float(cats.get("contacts",        {}).get("score", 0))

        row = {
            "trial_num":        trial_name,
            "trial_name":       trial_name,
            "tier1":            t1_score,
            "tier2_smooth":     float(cats.get("trajectory smoothness", {}).get("score", 0)),
            "tier2_duration":   float(cats.get("duration",              {}).get("score", 0)),
            "tier2_efficiency": float(cats.get("trajectory efficiency", {}).get("score", 0)),
            "tier2_penalty":    penalty,
            "tier3":            t3_score,
            "total":            t1_score + t2_score + t3_score,
        }
        rows.append(row)
    return rows


def run_seed(seed: int, policy: str, ground_truth: bool,
             timeout: int, dry_run: bool) -> list[dict] | None:
    """Run one seed. Returns list of per-trial score dicts, or None on failure."""
    results_dir = RESULTS_BASE / f"seed_{seed:05d}"
    results_dir.mkdir(parents=True, exist_ok=True)

    launch_cmd = build_launch_cmd(ground_truth)
    policy_cmd = build_policy_cmd(policy, ground_truth)

    env = os.environ.copy()
    env["AIC_RESULTS_DIR"] = str(results_dir)

    if dry_run:
        print(f"\n[seed {seed}] Results dir: {results_dir}")
        print(f"[seed {seed}] Eval launch:  {' '.join(launch_cmd)}")
        print(f"[seed {seed}] Policy node:  {' '.join(policy_cmd)}")
        return []

    print(f"\n[seed {seed}] Launching eval stack...")
    eval_proc = subprocess.Popen(
        launch_cmd, env=env,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )

    time.sleep(EVAL_STARTUP_WAIT)

    print(f"[seed {seed}] Launching policy node...")
    policy_proc = subprocess.Popen(
        policy_cmd, env=env,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )

    # Wait for the eval stack to exit naturally — aic_engine writes scoring.yaml
    # then exits, and shutdown_on_aic_engine_exit:=true tears down the launch.
    try:
        eval_proc.wait(timeout=timeout)
        print(f"[seed {seed}] Eval stack exited cleanly.")
    except subprocess.TimeoutExpired:
        print(f"[seed {seed}] TIMEOUT after {timeout}s", file=sys.stderr)
        eval_proc.kill()
        policy_proc.terminate()
        try:
            policy_proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            policy_proc.kill()
        return None
    finally:
        # Always clean up the policy node after eval exits
        policy_proc.terminate()
        try:
            policy_proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            policy_proc.kill()

    yaml_path = results_dir / SCORING_YAML
    if not yaml_path.exists():
        print(f"[seed {seed}] ERROR: {yaml_path} not found", file=sys.stderr)
        return None

    try:
        rows = parse_scoring_yaml(yaml_path)
        if len(rows) < 3:
            print(f"[seed {seed}] WARNING: only {len(rows)}/3 trials in scoring.yaml",
                  file=sys.stderr)
        return rows
    except Exception as e:
        print(f"[seed {seed}] ERROR parsing scoring.yaml: {e}", file=sys.stderr)
        return None


def compute_stats(seed_means: list[float]) -> dict:
    """Compute stats over per-seed means (not pooled trial scores)."""
    n = len(seed_means)
    if n == 0:
        return {"n": 0, "mean": 0.0, "std": 0.0, "se": 0.0, "mean_minus_se": 0.0}
    mean = sum(seed_means) / n
    variance = sum((x - mean) ** 2 for x in seed_means) / (n - 1) if n > 1 else 0.0
    std = math.sqrt(variance)
    se = std / math.sqrt(n)
    return {"n": n, "mean": mean, "std": std, "se": se, "mean_minus_se": mean - se}


def main():
    args = parse_args()
    RESULTS_BASE.mkdir(parents=True, exist_ok=True)

    csv_path = Path(args.output)
    fieldnames = [
        "seed", "trial_num", "trial_name",
        "tier1", "tier2_smooth", "tier2_duration",
        "tier2_efficiency", "tier2_penalty", "tier3", "total",
    ]

    all_seed_means = []  # one per completed seed; used for ship-decision stats
    written_rows = 0
    failed_seeds = 0

    with open(csv_path, "w", newline="") as csvfile:
        writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
        writer.writeheader()

        for i in range(args.seeds):
            seed = args.seed_start + i
            trial_rows = run_seed(
                seed=seed,
                policy=args.policy,
                ground_truth=args.ground_truth,
                timeout=args.timeout,
                dry_run=args.dry_run,
            )

            if trial_rows is None:
                print(f"[seed {seed}] Failed — skipping.")
                failed_seeds += 1
                continue

            seed_totals = []
            for row in trial_rows:
                out = {"seed": seed, **row}
                writer.writerow(out)
                csvfile.flush()
                seed_totals.append(row["total"])
                written_rows += 1
                t2_net = (row["tier2_smooth"] + row["tier2_duration"]
                          + row["tier2_efficiency"] + row["tier2_penalty"])
                print(f"  {row['trial_name']}: "
                      f"T1={row['tier1']:.0f} "
                      f"T2={t2_net:.1f} "
                      f"T3={row['tier3']:.1f} "
                      f"total={row['total']:.1f}")

            if seed_totals:
                all_seed_means.append(sum(seed_totals) / len(seed_totals))

    print(f"\n{'='*60}")
    print(f"Results written to: {csv_path}  ({written_rows} rows)")

    if failed_seeds:
        print(f"WARNING: {failed_seeds}/{args.seeds} seeds failed — "
              f"SE may be underestimated; investigate before ship decision.", file=sys.stderr)

    if args.dry_run:
        print("(dry-run: no scores collected)")
        return

    stats = compute_stats(all_seed_means)
    print(f"\nSummary over {stats['n']} seeds "
          f"(per-seed mean of up to 3 trials; {args.seeds} requested):")
    print(f"  mean        = {stats['mean']:.2f}")
    print(f"  std         = {stats['std']:.2f}")
    print(f"  SE          = {stats['se']:.2f}")
    print(f"  mean - SE   = {stats['mean_minus_se']:.2f}  ← ship decision metric")
    print()
    print("Ship decision rule: SHIP if (today.mean - today.SE) > yesterday.mean")
    print("Both TL and Oversight must concur before pinging token-holder.")


if __name__ == "__main__":
    main()
