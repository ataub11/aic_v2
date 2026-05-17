FROM ros:kilted-ros-base AS build

SHELL ["/bin/bash", "-c"]

# Install Python runtime deps and rmw_zenoh_cpp
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy \
        python3-opencv \
        python3-transforms3d \
        ros-kilted-rmw-zenoh-cpp \
    && rm -rf /var/lib/apt/lists/*

# Copy source packages
COPY aic_interfaces /ws_aic/src/aic/aic_interfaces
COPY aic_model /ws_aic/src/aic/aic_model
COPY aic_example_policies /ws_aic/src/aic/aic_example_policies
COPY ant_policy_node /ws_aic/src/aic/ant_policy_node

# Install ROS dependencies for our packages
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    cd /ws_aic && \
    . /opt/ros/kilted/setup.bash && \
    rosdep install --from-paths src --ignore-src --rosdistro kilted -yr && \
    rm -rf /var/lib/apt/lists/*

# Build only the packages needed at competition runtime
RUN cd /ws_aic && \
    . /opt/ros/kilted/setup.bash && \
    colcon build \
        --packages-select \
            aic_control_interfaces \
            aic_model_interfaces \
            aic_task_interfaces \
            aic_model \
            aic_example_policies \
            ant_policy_node \
        --merge-install \
        --executor sequential && \
    rm -rf /ws_aic/log /ws_aic/build /ws_aic/src

WORKDIR /ws_aic

COPY --chmod=755 <<"EOF" /entrypoint.sh
#!/bin/bash
set -e

. /ws_aic/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

# Accept either AIC_MODEL_ROUTER_ADDR (competition) or AIC_ROUTER_ADDR (local compose).
ROUTER_ADDR="${AIC_MODEL_ROUTER_ADDR:-$AIC_ROUTER_ADDR}"
if [[ -z "$ROUTER_ADDR" ]]; then
  echo "Either AIC_MODEL_ROUTER_ADDR or AIC_ROUTER_ADDR must be provided"
  exit 1
fi

# Auth is always required in competition (per docs/custom_dockerfile.md).
if [[ -z "$AIC_MODEL_PASSWD" ]]; then
  echo "AIC_MODEL_PASSWD must be provided"
  exit 1
fi
echo "model:$AIC_MODEL_PASSWD" >> /credentials.txt

ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/'"$ROUTER_ADDR"'"];transport/auth/usrpwd/user="model";transport/auth/usrpwd/password="'"$AIC_MODEL_PASSWD"'";transport/auth/usrpwd/dictionary_file="/credentials.txt"'
export ZENOH_CONFIG_OVERRIDE
echo "ZENOH_CONFIG_OVERRIDE=$ZENOH_CONFIG_OVERRIDE"
export ZENOH_ROUTER_CHECK_ATTEMPTS=-1
exec ros2 run aic_model aic_model "$@"
EOF

ENTRYPOINT ["/entrypoint.sh"]
CMD ["--ros-args", "-p", "policy:=ant_policy_node.ANT"]
