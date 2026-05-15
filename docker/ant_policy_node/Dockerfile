FROM docker.io/library/ros:kilted-ros-core AS build

ARG BUILD_VERSION=unknown
ENV ANT_BUILD_VERSION=${BUILD_VERSION}

RUN apt update && apt install -y git && \
    curl -fsSL https://pixi.sh/install.sh | bash
ENV PATH="/root/.pixi/bin:$PATH"

COPY aic_example_policies /ws_aic/src/aic/aic_example_policies
COPY aic_model /ws_aic/src/aic/aic_model
COPY aic_interfaces /ws_aic/src/aic/aic_interfaces
COPY ant_policy_node /ws_aic/src/aic/ant_policy_node

COPY docker/ant_policy_node/pixi.toml /ws_aic/src/aic/pixi.toml
COPY docker/ant_policy_node/pixi.lock /ws_aic/src/aic/pixi.lock
COPY pixi_env_setup.sh robostack_mapping.json /ws_aic/src/aic/

SHELL ["/bin/bash", "-c"]
RUN --mount=type=cache,target=/root/.cache/rattler/cache --mount=type=cache,target=/ws_aic/src/aic/.pixi/build \
    cd /ws_aic/src/aic && pixi install

# Bug 90: BuildKit cache mounts are not invalidated by preceding COPY layers.
# Force-copy fresh source .py files into the pixi env after install so the
# deployed image always contains exactly what is in the source tree.
RUN PIXI_PKG=/ws_aic/src/aic/.pixi/envs/default/lib/python3.12/site-packages/ant_policy_node && \
    SRC=/ws_aic/src/aic/ant_policy_node/ant_policy_node && \
    if [[ ! -d "$PIXI_PKG" ]]; then \
      echo "ERROR: pixi env package dir $PIXI_PKG not found — pixi install failed or env path changed"; \
      exit 1; \
    fi && \
    cp -f "$SRC"/*.py "$PIXI_PKG/" && \
    for f in "$SRC"/*.png "$SRC"/*.onnx; do [[ -f "$f" ]] && cp -f "$f" "$PIXI_PKG/"; done; \
    echo "Synced ant_policy_node source into pixi env:" && \
    ls "$PIXI_PKG"/*.py && (ls "$PIXI_PKG"/*.png 2>/dev/null || true)

WORKDIR /ws_aic/src/aic
COPY --chmod=755 <<"EOF" /entrypoint.sh
#!/bin/bash
set -e

export RMW_IMPLEMENTATION=rmw_zenoh_cpp

if [[ -z "$AIC_MODEL_ROUTER_ADDR" ]]; then
  echo "ERROR: AIC_MODEL_ROUTER_ADDR must be provided"
  exit 1
fi

if [[ -z "$AIC_MODEL_PASSWD" ]]; then
  echo "ERROR: AIC_MODEL_PASSWD must be provided"
  exit 1
fi

# Write credentials file (overwrite, not append, to keep it clean on restart)
echo "model:$AIC_MODEL_PASSWD" > /credentials.txt

# Build Zenoh config: connect + listen + disable shared_memory + auth.
# Matches the working aic v25 format (connect/listen/shmem/auth all present).
ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/'"$AIC_MODEL_ROUTER_ADDR"'"]'
ZENOH_CONFIG_OVERRIDE+=';listen/endpoints=["tcp/0.0.0.0:0"]'
ZENOH_CONFIG_OVERRIDE+=';transport/shared_memory/enabled=false'
ZENOH_CONFIG_OVERRIDE+=';transport/auth/usrpwd/user="model"'
ZENOH_CONFIG_OVERRIDE+=';transport/auth/usrpwd/password="'"$AIC_MODEL_PASSWD"'"'
ZENOH_CONFIG_OVERRIDE+=';transport/auth/usrpwd/dictionary_file="/credentials.txt"'
export ZENOH_CONFIG_OVERRIDE
export ZENOH_ROUTER_CHECK_ATTEMPTS=-1
echo "ZENOH_CONFIG_OVERRIDE=$ZENOH_CONFIG_OVERRIDE"

exec pixi run --as-is ros2 run aic_model aic_model --ros-args -p policy:=ant_policy_node.ANT
EOF

ENTRYPOINT ["/entrypoint.sh"]
