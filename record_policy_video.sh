#!/usr/bin/env bash
# record_policy_video.sh — Capture a split-screen policy showcase video.
#
# Left panel:  Gazebo 3D isometric robot view (screen recording)
# Right panel: Center camera top-down board view (ROS2 topic subscriber)
#
# Output: /home/ataub/Repos/aic_v2/policy_video.mp4

set -e

REPO="/home/ataub/Repos/aic_v2"
RESULTS_BASE="/home/ataub/aic_results"
EVAL_IMAGE="ghcr.io/intrinsic-dev/aic/aic_eval:latest"
RUN_TAG="video_$(date +%Y%m%d_%H%M%S)"
OUT_DIR="/tmp/${RUN_TAG}"
mkdir -p "$OUT_DIR/camera_frames"

echo "=== record_policy_video.sh ==="
echo "  Output dir: $OUT_DIR"
echo "  Final video: $REPO/policy_video.mp4"
echo ""

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:7447"];transport/shared_memory/enabled=false'
export PYTHONPATH="$REPO/ant_policy_node:${PYTHONPATH:-}"

# Allow X11 connections from Docker
xhost +local:docker 2>/dev/null || true

# ── 1. Start sim with Gazebo GUI ──────────────────────────────────────────────
pkill -9 -f "lib/aic_model/aic_model" 2>/dev/null || true
pkill -9 -f "ros2 run aic_model" 2>/dev/null || true
sleep 1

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
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v /run/user/1000/gdm/Xauthority:/root/.Xauthority \
    -e XAUTHORITY=/root/.Xauthority \
    "$EVAL_IMAGE" \
        ground_truth:=false \
        start_aic_engine:=true \
        shutdown_on_aic_engine_exit:=true \
        gazebo_gui:=true \
        launch_rviz:=false \
    > "$OUT_DIR/eval.log" 2>&1 &
EVAL_PID=$!
echo "Sim PID: $EVAL_PID"

# ── 2. Wait for zenoh ─────────────────────────────────────────────────────────
echo "Waiting for zenoh on port 7447..."
WAIT=0
while [ "$WAIT" -lt 30 ]; do
    nc -z localhost 7447 2>/dev/null && break
    sleep 1; WAIT=$(( WAIT + 1 ))
done
echo "  Zenoh ready at ${WAIT}s"

# Extra wait for Gazebo GUI to open and render
echo "Waiting 15s for Gazebo GUI to open..."
sleep 15

# ── 3. Start screen recording (full 1920x1080, left 960px = Gazebo) ───────────
ffmpeg -f x11grab -r 24 -s 1920x1080 -i :0.0 \
    -c:v libx264 -preset ultrafast -crf 23 -pix_fmt yuv420p \
    "$OUT_DIR/screen.mp4" \
    > "$OUT_DIR/ffmpeg_screen.log" 2>&1 &
FFMPEG_PID=$!
echo "Screen recording PID: $FFMPEG_PID"

# ── 4. Launch policy ──────────────────────────────────────────────────────────
pixi run --as-is ros2 run aic_model aic_model \
    --ros-args \
    -p policy:=ant_policy_node.ANT \
    -p use_sim_time:=true \
    > "$OUT_DIR/policy.log" 2>&1 &
POLICY_PID=$!
echo "Policy PID: $POLICY_PID"

# ── 5. Start camera frame capture ─────────────────────────────────────────────
pixi run --as-is python3 "$REPO/capture_camera_frames.py" \
    "$OUT_DIR/camera_frames" 10.0 \
    > "$OUT_DIR/capture.log" 2>&1 &
CAPTURE_PID=$!
echo "Camera capture PID: $CAPTURE_PID"

# ── 6. Wait for all 3 trials to complete ─────────────────────────────────────
echo "Waiting for scoring.yaml update (3 trials ≈ 235s)..."
MTIME_BEFORE=$(stat -c %Y "$RESULTS_BASE/scoring.yaml" 2>/dev/null || echo 0)
ELAPSED=0
while [ "$ELAPSED" -lt 600 ]; do
    MTIME_NOW=$(stat -c %Y "$RESULTS_BASE/scoring.yaml" 2>/dev/null || echo 0)
    if [ "$MTIME_NOW" -gt "$MTIME_BEFORE" ]; then
        echo "  Trials complete at ${ELAPSED}s"
        break
    fi
    ! kill -0 "$EVAL_PID" 2>/dev/null && echo "  Sim exited at ${ELAPSED}s" && break
    sleep 5; ELAPSED=$(( ELAPSED + 5 ))
done

# Extra buffer so the final insertion motion is captured
sleep 8

# ── 7. Stop all capture processes ────────────────────────────────────────────
kill "$FFMPEG_PID" 2>/dev/null || true
wait "$FFMPEG_PID" 2>/dev/null || true
kill "$CAPTURE_PID" 2>/dev/null || true
wait "$CAPTURE_PID" 2>/dev/null || true
kill -9 "$POLICY_PID" 2>/dev/null || true
pkill -9 -P "$POLICY_PID" 2>/dev/null || true
pkill -9 -f "lib/aic_model/aic_model" 2>/dev/null || true
wait "$POLICY_PID" 2>/dev/null || true
sleep 2
kill "$EVAL_PID" 2>/dev/null || true
wait "$EVAL_PID" 2>/dev/null || true

echo ""
echo "=== Encoding video ==="

# ── 8. Encode camera frames → video ──────────────────────────────────────────
N_FRAMES=$(ls "$OUT_DIR/camera_frames"/frame_*.jpg 2>/dev/null | wc -l)
echo "  Camera frames: $N_FRAMES"

if [ "$N_FRAMES" -gt 0 ]; then
    ffmpeg -r 10 -i "$OUT_DIR/camera_frames/frame_%06d.jpg" \
        -c:v libx264 -preset fast -crf 23 -pix_fmt yuv420p \
        "$OUT_DIR/camera_view.mp4" \
        > "$OUT_DIR/ffmpeg_camera.log" 2>&1
    echo "  Camera video encoded."
else
    echo "  WARNING: no camera frames captured — using blank placeholder"
    ffmpeg -f lavfi -i "color=c=black:s=640x480:r=10:d=240" \
        -c:v libx264 -pix_fmt yuv420p \
        "$OUT_DIR/camera_view.mp4" \
        > "$OUT_DIR/ffmpeg_camera.log" 2>&1
fi

# ── 9. Crop Gazebo from left half of screen recording ────────────────────────
# Gazebo GUI typically opens maximised or fills the primary monitor.
# Crop: full height, left 960px (right 960px usually has desktop/taskbar).
# Adjust CROP_X/CROP_W if Gazebo appears in a different region.
CROP_W=960
CROP_H=1080
CROP_X=0
CROP_Y=0

ffmpeg -i "$OUT_DIR/screen.mp4" \
    -vf "crop=${CROP_W}:${CROP_H}:${CROP_X}:${CROP_Y}" \
    -c:v libx264 -preset fast -crf 23 -pix_fmt yuv420p \
    "$OUT_DIR/gazebo_cropped.mp4" \
    > "$OUT_DIR/ffmpeg_crop.log" 2>&1
echo "  Gazebo crop encoded."

# ── 10. Combine: scale both to 720p height, hstack, add labels ───────────────
SCORE=$(python3 -c "
import yaml, sys
try:
    d = yaml.safe_load(open('$RESULTS_BASE/scoring.yaml'))
    print(f\"{d['total']:.1f}\")
except: print('?')
" 2>/dev/null)

ffmpeg \
    -i "$OUT_DIR/gazebo_cropped.mp4" \
    -i "$OUT_DIR/camera_view.mp4" \
    -filter_complex "
    [0:v]scale=-2:720,setsar=1,
        drawtext=text='Gazebo — Isometric View':
            fontsize=22:fontcolor=white:x=10:y=10:
            box=1:boxcolor=black@0.5:boxborderw=4[left];
    [1:v]scale=-2:720,setsar=1,
        drawtext=text='Center Camera — Board View':
            fontsize=22:fontcolor=white:x=10:y=10:
            box=1:boxcolor=black@0.5:boxborderw=4[right];
    [left][right]hstack=inputs=2[stacked];
    [stacked]drawtext=
        text='AIC Qualification — UR5e Cable Insertion  |  Score\: ${SCORE} pts':
        fontsize=26:fontcolor=white:x=(w-text_w)/2:y=h-40:
        box=1:boxcolor=black@0.6:boxborderw=6[v]
    " \
    -map "[v]" \
    -c:v libx264 -preset fast -crf 20 -pix_fmt yuv420p -movflags +faststart \
    "$REPO/policy_video.mp4" \
    > "$OUT_DIR/ffmpeg_combine.log" 2>&1

echo ""
echo "══════════════════════════════════════════"
echo "Video saved: $REPO/policy_video.mp4"
echo "Score shown: ${SCORE} pts"
SIZE=$(du -sh "$REPO/policy_video.mp4" 2>/dev/null | cut -f1)
echo "File size:   $SIZE"
echo "Temp files:  $OUT_DIR"
