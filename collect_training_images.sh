#!/usr/bin/env bash
# collect_training_images.sh — Run N sim trials to accumulate ML training images.
#
# Each run starts a fresh Docker container (docker run --rm) with the sim,
# then launches the policy on the host. Both share localhost:7447 via host
# networking. --rm guarantees no stale zenohd/gz processes between runs.
#
# Usage:
#   bash collect_training_images.sh [N_RUNS]
#   N_RUNS defaults to 5

set -e

REPO="/home/ataub/Repos/aic_v2"
DEBUG_IMG_DIR="/home/ataub/aic_results/debug_images"
RESULTS_BASE="/home/ataub/aic_results"
EVAL_IMAGE="ghcr.io/intrinsic-dev/aic/aic_eval:latest"

N_RUNS="${1:-5}"
EVAL_STARTUP_WAIT=30   # seconds for zenoh router + Gazebo to be ready
EVAL_TIMEOUT=600       # per-run timeout (3 trials × ~150s + margin)

cd "$REPO"

# Verify the eval image is available locally
if ! docker image inspect "$EVAL_IMAGE" &>/dev/null; then
    echo "ERROR: Docker image '$EVAL_IMAGE' not found locally."
    echo "  Pull it with: docker pull $EVAL_IMAGE"
    exit 1
fi

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:7447"];transport/shared_memory/enabled=false'
export PYTHONPATH="$REPO/ant_policy_node:${PYTHONPATH:-}"

echo "=== collect_training_images.sh ==="
echo "  Runs:    $N_RUNS"
echo "  Image:   $EVAL_IMAGE"
echo "  Results: $RESULTS_BASE"
echo ""

FAILED=0

for i in $(seq 1 "$N_RUNS"); do
    RUN_TAG="collect_$(date +%Y%m%d_%H%M%S)"
    echo "──────────────────────────────────────────"
    echo "Run $i / $N_RUNS  [$RUN_TAG]"

    # Fresh container per run: --rm auto-cleans on exit, no stale port 7447 conflicts.
    # GZ_IP=127.0.0.1 forces gz-transport to use loopback instead of multicast,
    # so the clock bridge connects before aic_engine's 10s timeout fires.
    docker run --rm \
        --network host \
        --gpus all \
        -e AIC_ENABLE_ACL=false \
        -e DISPLAY=:0 \
        -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
        -e GZ_IP=127.0.0.1 \
        -e AIC_RESULTS_DIR="$RESULTS_BASE" \
        -v /home/ataub:/home/ataub \
        -v /tmp:/tmp \
        "$EVAL_IMAGE" \
            ground_truth:=false \
            start_aic_engine:=true \
            shutdown_on_aic_engine_exit:=true \
            gazebo_gui:=false \
            launch_rviz:=false \
        > "/tmp/${RUN_TAG}_eval.log" 2>&1 &
    EVAL_PID=$!
    echo "  Sim PID: $EVAL_PID  (log: /tmp/${RUN_TAG}_eval.log)"

    # Kill any leftover aic_model processes from prior runs. The binary path
    # is lib/aic_model/aic_model — pkill -f "aic_model aic_model" (space) does
    # NOT match the orphaned binary (which has a slash). Use the path pattern
    # and SIGKILL since SIGTERM is ignored by the pixi grandchild process.
    pkill -9 -f "lib/aic_model/aic_model" 2>/dev/null || true
    pkill -9 -f "ros2 run aic_model" 2>/dev/null || true
    sleep 1

    # Poll for zenoh router to bind port 7447 (usually < 2s), then launch policy.
    # aic_engine starts trials ~5s after container start — must connect before that.
    echo "  Waiting for zenoh on port 7447..."
    ZENOH_WAIT=0
    while [ "$ZENOH_WAIT" -lt "$EVAL_STARTUP_WAIT" ]; do
        if nc -z localhost 7447 2>/dev/null; then
            echo "  Zenoh ready at ${ZENOH_WAIT}s"
            break
        fi
        sleep 1
        ZENOH_WAIT=$(( ZENOH_WAIT + 1 ))
    done
    if [ "$ZENOH_WAIT" -ge "$EVAL_STARTUP_WAIT" ]; then
        echo "  WARNING: zenoh never appeared on port 7447 after ${EVAL_STARTUP_WAIT}s"
    fi

    # Launch policy on host (connects to zenoh router at localhost:7447)
    pixi run --as-is ros2 run aic_model aic_model \
        --ros-args \
        -p policy:=ant_policy_node.ANT \
        -p use_sim_time:=true \
        > "/tmp/${RUN_TAG}_policy.log" 2>&1 &
    POLICY_PID=$!
    echo "  Policy PID: $POLICY_PID"

    # Poll for scoring.yaml — written by aic_engine when all 3 trials complete
    ELAPSED=0
    SCORING_YAML="$RESULTS_BASE/scoring.yaml"
    MTIME_BEFORE=$(stat -c %Y "$SCORING_YAML" 2>/dev/null || echo 0)

    while [ "$ELAPSED" -lt "$EVAL_TIMEOUT" ]; do
        MTIME_NOW=$(stat -c %Y "$SCORING_YAML" 2>/dev/null || echo 0)
        if [ "$MTIME_NOW" -gt "$MTIME_BEFORE" ]; then
            echo "  scoring.yaml updated after ${ELAPSED}s — trials complete"
            break
        fi
        if ! kill -0 "$EVAL_PID" 2>/dev/null; then
            echo "  Eval container exited after ${ELAPSED}s"
            break
        fi
        sleep 5
        ELAPSED=$(( ELAPSED + 5 ))
    done

    # pixi spawns a 3-process tree (pixi→ros2→aic_model). Kill all layers:
    # the binary grandchild (lib/aic_model/aic_model) orphans on pixi death.
    kill -9 "$POLICY_PID" 2>/dev/null || true
    pkill -9 -P "$POLICY_PID" 2>/dev/null || true
    pkill -9 -f "lib/aic_model/aic_model" 2>/dev/null || true
    wait "$POLICY_PID" 2>/dev/null || true
    sleep 2
    kill "$EVAL_PID" 2>/dev/null || true
    wait "$EVAL_PID" 2>/dev/null || true

    if [ "$ELAPSED" -ge "$EVAL_TIMEOUT" ]; then
        echo "  WARNING: timed out after ${EVAL_TIMEOUT}s"
        FAILED=$(( FAILED + 1 ))
    fi

    # Archive + auto-label debug images
    N_IMGS=$(ls "$DEBUG_IMG_DIR"/*.png 2>/dev/null | wc -l)
    echo "  Debug images: $N_IMGS"
    if [ "$N_IMGS" -gt 0 ]; then
        bash "$REPO/ml_training/collect_images.sh" "$RUN_TAG" 2>&1 \
            | grep -E "Archived|Auto-labeled|Staged|STAGED|  OK " || true
    fi

    echo ""
    # Brief pause between runs to let ports fully release
    sleep 5
done

echo "══════════════════════════════════════════"
echo "Collection complete:"
echo "  Runs:            $N_RUNS  ($FAILED timed out)"
echo "  Dataset size:    $(ls "$REPO/ml_training/dataset/labels"/*.txt 2>/dev/null | wc -l) labeled images"
echo "  Staged (manual): $(ls "$REPO/ml_training/raw_images/unlabeled"/*.png 2>/dev/null | wc -l) in unlabeled/"
N_TOTAL=$(ls "$REPO/ml_training/dataset/labels"/*.txt 2>/dev/null | wc -l)
if [ "$N_TOTAL" -ge 50 ]; then
    echo ""
    echo "READY TO TRAIN: python3 $REPO/ml_training/train_sfp_detector.py"
else
    echo "  Need $(( 50 - N_TOTAL )) more labeled images before training"
fi
