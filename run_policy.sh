#!/usr/bin/env bash
set -e
cd /home/ataub/Repos/aic_v2
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:7447"];transport/shared_memory/enabled=false'
export PYTHONPATH=/home/ataub/Repos/aic_v2/ant_policy_node:${PYTHONPATH:-}
exec pixi run --as-is ros2 run aic_model aic_model \
  --ros-args \
  -p policy:=ant_policy_node.ANT \
  -p use_sim_time:=true
