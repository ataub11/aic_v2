# Eng E — seed_sweep.py Validation Guide (Day 2, May 10 2026)

---

## Section 1 — EVAL_LAUNCH_PREFIX and POLICY_PREFIX

### How the two-component architecture works

The eval stack (Gazebo + aic_engine) and the policy node run in separate processes and potentially separate environments. The harness fires them with different prefixes:

- `EVAL_LAUNCH_PREFIX` wraps the `ros2 launch aic_bringup aic_gz_bringup.launch.py ...` call.
- `POLICY_PREFIX` wraps the `ros2 run aic_model aic_model ...` call.

### (a) Running natively on the workspace machine with pixi

Both processes need the pixi environment to resolve `ros2`, ROS packages, and Python imports. Set:

```python
EVAL_LAUNCH_PREFIX = ["pixi", "run"]
POLICY_PREFIX      = ["pixi", "run"]
```

Rationale: `pixi run` activates the pixi environment (which sources the ROS 2 Kilted Kaiju install, sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, and applies `pixi_env_setup.sh`) before executing the command. Without this prefix, `ros2` will not be on PATH and the ROS package index will not be visible. This mirrors exactly the Step 3 invocation in `getting_started.md`:

```
pixi run ros2 run aic_model aic_model --ros-args -p use_sim_time:=true -p policy:=...
```

and the native launch pattern from `aic_bringup/README.md`:

```
source ~/ws_aic/install/setup.bash   # pixi run handles this automatically
ros2 launch aic_bringup aic_gz_bringup.launch.py ...
```

The `pixi_env_setup.sh` activation script also sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, which is required for Zenoh transport.

### (b) Running inside the eval container (distrobox or Docker)

Inside the container the workspace is pre-built and sourced by `/entrypoint.sh` (which runs `. /ws_aic/install/setup.bash` and sets `RMW_IMPLEMENTATION=rmw_zenoh_cpp`). The container's `ros2` binary is already on PATH. pixi is not installed in the container. Set:

```python
EVAL_LAUNCH_PREFIX = []
POLICY_PREFIX      = []
```

Note: the `docker-compose.yaml` shows that in the containerised submission workflow the eval and model services are separate containers on the same Docker network. In that topology, seed_sweep.py would not be the launch mechanism — the compose file launches both sides. If you are running seed_sweep.py from inside a distrobox session (i.e., `distrobox enter -r aic_eval`), the workspace is already sourced on shell entry, so empty prefixes are correct there too.

### Summary table

| Execution context | `EVAL_LAUNCH_PREFIX` | `POLICY_PREFIX` |
|---|---|---|
| Native workspace (pixi) | `["pixi", "run"]` | `["pixi", "run"]` |
| Inside eval container / distrobox | `[]` | `[]` |

---

## Section 2 — Smoke-test runbook (exact commands)

Run all commands from the repo root (`/home/ataub/Repos/aic_v2`) unless noted.

### Step 1 — Dry-run (no processes spawned)

```bash
cd /home/ataub/Repos/aic_v2
python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 1 \
  --dry-run \
  --output /tmp/smoke_dry.csv
```

**Success looks like:** Three `[seed 0]` lines printed — Results dir, Eval launch command, Policy node command — followed by the summary line `(dry-run: no scores collected)`. The CSV is created and contains only the header row. No child processes are spawned.

**If it fails:**
- `ModuleNotFoundError: yaml` — run with `pixi run python seed_sweep.py ...` (yaml is a pixi-managed dependency).
- `SyntaxError` — Python version mismatch; confirm `python --version` is 3.10+ (required for `list[dict] | None` union type hint on line 150).
- Check that the printed Eval launch command begins with `pixi run ros2 launch aic_bringup aic_gz_bringup.launch.py` and the Policy command begins with `pixi run ros2 run aic_model aic_model`. If the prefixes are wrong, correct `EVAL_LAUNCH_PREFIX` / `POLICY_PREFIX` in `seed_sweep.py` per Section 1.

### Step 2 — Verify YAML parser on a known fixture

Before launching any live seed, confirm the parser handles the real schema. Create a minimal fixture:

```bash
mkdir -p /tmp/aic_results/seed_sweep/seed_00000
cat > /tmp/aic_results/seed_sweep/seed_00000/scoring.yaml <<'EOF'
total: 150.0
trial_1:
  tier_1: {score: 50, message: "ok"}
  tier_2:
    score: 60
    categories:
      trajectory smoothness: {score: 20, message: ""}
      trajectory efficiency: {score: 15, message: ""}
      duration: {score: 25, message: ""}
      insertion force: {score: -5, message: ""}
      contacts: {score: -5, message: ""}
  tier_3: {score: 40, message: "ok"}
trial_2:
  tier_1: {score: 45, message: "ok"}
  tier_2:
    score: 55
    categories:
      trajectory smoothness: {score: 18, message: ""}
      trajectory efficiency: {score: 12, message: ""}
      duration: {score: 25, message: ""}
      insertion force: {score: 0, message: ""}
      contacts: {score: 0, message: ""}
  tier_3: {score: 35, message: "ok"}
trial_3:
  tier_1: {score: 48, message: "ok"}
  tier_2:
    score: 58
    categories:
      trajectory smoothness: {score: 19, message: ""}
      trajectory efficiency: {score: 14, message: ""}
      duration: {score: 25, message: ""}
      insertion force: {score: -2, message: ""}
      contacts: {score: -3, message: ""}
  tier_3: {score: 38, message: "ok"}
EOF
```

Then exercise the parser directly:

```bash
pixi run python - <<'EOF'
import sys
sys.path.insert(0, "/home/ataub/Repos/aic_v2")
from seed_sweep import parse_scoring_yaml
from pathlib import Path
rows = parse_scoring_yaml(Path("/tmp/aic_results/seed_sweep/seed_00000/scoring.yaml"))
assert len(rows) == 3, f"Expected 3 rows, got {len(rows)}"
for r in rows:
    print(r)
    assert "total" in r and r["total"] > 0
print("YAML parser OK")
EOF
```

**Success looks like:** Three dict lines printed with non-zero totals, followed by `YAML parser OK`.

**If it fails:**
- `KeyError` or `AssertionError` — the fixture schema does not match what `parse_scoring_yaml` expects. Check that the category key spellings (`trajectory smoothness`, `trajectory efficiency`, `duration`, `insertion force`, `contacts`) exactly match the live `scoring.yaml` written by `aic_engine`. Adjust the parser's `.get()` key strings accordingly.

### Step 3 — Single live seed

Ensure the pixi environment can find `ros2` and that Zenoh is available:

```bash
pixi run ros2 topic list   # should return at least /rosout without error
```

Then run one live seed with a generous timeout:

```bash
AIC_RESULTS_DIR=/tmp/aic_results/seed_sweep \
pixi run python /home/ataub/Repos/aic_v2/seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 1 \
  --seed-start 0 \
  --timeout 900 \
  --output /tmp/smoke_seed0.csv
```

**Success looks like:**
- `[seed 0] Launching eval stack...` printed immediately.
- After `EVAL_STARTUP_WAIT` (25 s): `[seed 0] Launching policy node...`.
- After all three trials complete (up to ~540 s for ANT): `[seed 0] Eval stack exited cleanly.`
- Three score lines printed, e.g. `trial_1: T1=50 T2=47.0 T3=40.0 total=137.0`.
- Final summary block with `mean`, `std`, `SE`, `mean - SE`.
- `/tmp/smoke_seed0.csv` exists and has 4 lines (header + 3 trial rows).

**If it fails — checklist:**
- **TIMEOUT after Ns** — increase `--timeout` or check that `aic_engine` is actually running (look for the `aic_model not found, retrying` log from Gazebo). If `EVAL_STARTUP_WAIT=25` is too short for your machine (e.g., slow NVMe or CPU-only), increase it in `seed_sweep.py` — see Section 4.
- **scoring.yaml not found** — the eval stack exited before writing results. Check the eval process stderr by temporarily removing `stderr=subprocess.DEVNULL` from `subprocess.Popen` in `run_seed()` for diagnostics.
- **only N/3 trials** — partial run; see Section 4.
- **pixi run: command not found** — install pixi or add it to PATH: `export PATH="$HOME/.pixi/bin:$PATH"`.

### Step 4 — Verify CSV output

```bash
python - <<'EOF'
import csv, sys
path = "/tmp/smoke_seed0.csv"
rows = list(csv.DictReader(open(path)))
expected_cols = {"seed","trial_num","trial_name","tier1","tier2_smooth",
                 "tier2_duration","tier2_efficiency","tier2_penalty","tier3","total"}
assert set(rows[0].keys()) == expected_cols, f"Column mismatch: {set(rows[0].keys())}"
assert len(rows) == 3, f"Expected 3 rows, got {len(rows)}"
print(f"CSV OK: {len(rows)} rows, columns correct")
for r in rows:
    print(r)
EOF
```

**Success looks like:** `CSV OK: 3 rows, columns correct` and three data rows.

---

## Section 3 — Day 1 baseline sweep instructions

### Exact command — 5-seed ANT baseline

Run from the repo root, natively with pixi:

```bash
cd /home/ataub/Repos/aic_v2
pixi run python seed_sweep.py \
  --policy aic_example_policies.ros.ANT \
  --seeds 5 \
  --seed-start 0 \
  --output day2_outputs/ant_baseline_5seed.csv
```

- Policy module path: `aic_example_policies.ros.ANT`
- Seed count: `5` (seeds 0–4)
- Output file: `day2_outputs/ant_baseline_5seed.csv`

The harness will print a summary block at the end. Example expected output:

```
Summary over 15 trial scores (5 seeds × 3 trials = up to 15 rows):
  mean        = <value>
  std         = <value>
  SE          = <value>
  mean - SE   = <value>  ← ship decision metric
```

### What to do with the results

1. Let the sweep finish completely (all 5 seeds). Do not Ctrl-C early.
2. Record the `mean - SE` value from the printed summary block. This is `today.mean - today.SE` in the ship decision rule.
3. Store the CSV: `day2_outputs/ant_baseline_5seed.csv` is already written incrementally (flushed after every trial row), so it is safe even if the sweep is interrupted early.

### Where to record `yesterday.mean`

Write the `mean - SE` value into:

```
/home/ataub/Repos/aic_v2/day2_outputs/ship_decision.txt
```

Format:

```
yesterday.mean = <float>   # ANT baseline 5-seed, Day 2 May 10 2026
```

TL reads this file at 14:30 PST and applies the rule:

```
SHIP  if  (today.mean - today.SE)  >  yesterday.mean
SKIP  if  (today.mean - today.SE)  <= yesterday.mean
```

Both TL and Oversight must concur before pinging the token-holder (as documented in seed_sweep.py line 15).

---

## Section 4 — Known issues to watch

### 1. EVAL_STARTUP_WAIT timing (hardcoded 25 s)

**Risk:** If the machine is slow (cold SSD, no GPU, high CPU load), Gazebo and `aic_engine` may not be ready in 25 seconds. The policy node starts connecting before `aic_engine` is up. `aic_engine` has a 30-second model-discovery timeout (`model_discovery_timeout_seconds` default in `aic_bringup/README.md`). If the policy node starts with less than 5 s of margin before that deadline, it may be missed and the entire seed fails with no `scoring.yaml`.

**Detection:** Seeds that produce no `scoring.yaml` and exit via the `TIMEOUT` path, or seeds that exit cleanly but with zero-row CSVs and the warning `ERROR: scoring.yaml not found`.

**Mitigation:**
- On the workspace machine, benchmark actual startup with `time pixi run ros2 launch aic_bringup aic_gz_bringup.launch.py gazebo_gui:=false launch_rviz:=false start_aic_engine:=true` and watch for `aic_engine: waiting for aic_model`. Measure wall-clock seconds until that log line appears.
- If startup takes >20 s, increase `EVAL_STARTUP_WAIT` to 40 and `model_discovery_timeout_seconds` in `build_launch_cmd()` accordingly: add `"model_discovery_timeout_seconds:=60"` to the launch args list.
- For the full 20-seed sweep, consider increasing `--timeout` to 1080 (3 trials × 240 s + 360 s margin) on slower machines.

### 2. Partial trial YAML (fewer than 3 trials)

**Risk:** If `aic_engine` is killed mid-run (e.g., OOM, Gazebo crash, or the harness timeout fires), it may write a `scoring.yaml` with only 1 or 2 `trial_N` keys. The parser will return fewer than 3 rows and print a WARNING. Those rows will still be written to the CSV with their actual seed value.

**Detection:** The warning line `WARNING: only N/3 trials in scoring.yaml` on stderr. After the sweep, check:

```bash
python - <<'EOF'
import csv
rows = list(csv.DictReader(open("day2_outputs/ant_baseline_5seed.csv")))
from collections import Counter
counts = Counter(r["seed"] for r in rows)
for seed, n in sorted(counts.items()):
    status = "OK" if n == 3 else f"PARTIAL ({n}/3)"
    print(f"seed {seed}: {status}")
EOF
```

**Mitigation:** Re-run individual failed seeds using `--seed-start <failed_seed> --seeds 1 --output partial_reseed.csv` and manually merge rows into the master CSV, or simply exclude partial seeds from stats. Do not mix partial and full seeds in the same `mean - SE` calculation used for the ship decision.

### 3. scoring.yaml schema edge cases

**Risk:** The `parse_scoring_yaml` function uses `.get("score", 0)` with a silent fallback of 0. If `aic_engine` changes a key name (e.g., `tier_1` vs `tier1`, `insertion force` vs `insertion_force`) or adds a new category, values will silently be 0 rather than raising an error. The `total` column in the CSV is recomputed as `tier1 + tier2 + tier3` (not read from the YAML `total:` field), so schema drift in tier breakdown keys will produce a CSV `total` that disagrees with the YAML-level `total`.

**Detection:** After each seed, compare recomputed total against the YAML-level `total`:

```bash
python - <<'EOF'
import yaml, sys
from pathlib import Path
import glob
for ypath in sorted(glob.glob(str(Path.home() / "aic_results/seed_sweep/*/scoring.yaml"))):
    with open(ypath) as f:
        d = yaml.safe_load(f)
    yaml_total = float(d.get("total", 0))
    # recomputed total across all trials
    recomputed = 0
    for k, v in d.items():
        if k == "total" or not isinstance(v, dict):
            continue
        t1 = float(v.get("tier_1", {}).get("score", 0))
        t2 = float(v.get("tier_2", {}).get("score", 0))
        t3 = float(v.get("tier_3", {}).get("score", 0))
        recomputed += t1 + t2 + t3
    delta = abs(yaml_total - recomputed)
    flag = "  <<< MISMATCH" if delta > 0.01 else ""
    print(f"{Path(ypath).parent.name}: yaml_total={yaml_total:.2f} recomputed={recomputed:.2f}{flag}")
EOF
```

**Mitigation:** If mismatches appear, inspect the raw YAML for key name changes and update the `.get()` key strings in `parse_scoring_yaml`. Categories to watch: the parser reads `trajectory smoothness`, `trajectory efficiency`, `duration`, `insertion force`, `contacts` — these must match `Score::serialize()` output in `aic_engine.cpp` exactly, including spaces.

### 4. Policy node lingering after eval exit

**Risk:** After `eval_proc` exits cleanly, the harness calls `policy_proc.terminate()` and waits 10 s for it to exit. If the policy is blocked on a ROS subscription or network call, it may not respond to SIGTERM. `policy_proc.kill()` is the fallback, but an unkilled zombie on seed N can leave a stale ROS node name that causes seed N+1 to fail node discovery.

**Detection:** Check for lingering processes between seeds:

```bash
pgrep -a -f "ros2 run aic_model" && echo "LINGERING POLICY NODE DETECTED"
```

**Mitigation:** If a stale node is detected, kill it manually before the next seed or add a brief `time.sleep(3)` between seeds in the `main()` loop. Longer term, add `--ros-args --remap __node:=aic_model_seed_{seed}` to the policy command to avoid node-name collisions across seeds.

### 5. CSV not written for failed seeds

**Risk:** `run_seed()` returns `None` for timeout/crash, and the main loop prints `Failed — skipping` without writing any rows for that seed. If multiple seeds fail, the CSV may have fewer rows than expected and the stats will be computed on a smaller sample without explicit warning.

**Detection:** After the sweep, count expected vs actual rows:

```bash
python - <<'EOF'
import csv
rows = list(csv.DictReader(open("day2_outputs/ant_baseline_5seed.csv")))
print(f"Total rows: {len(rows)} (expected {5*3}=15)")
seeds_seen = sorted(set(int(r["seed"]) for r in rows))
seeds_expected = list(range(5))
missing = [s for s in seeds_expected if s not in seeds_seen]
if missing:
    print(f"Missing seeds: {missing}")
else:
    print("All seeds present")
EOF
```

**Mitigation:** If more than 1 seed fails, investigate root cause before running the full 20-seed sweep. Do not use a `mean - SE` computed from a degraded sample (fewer than 4 of 5 seeds) as the ship decision baseline.
