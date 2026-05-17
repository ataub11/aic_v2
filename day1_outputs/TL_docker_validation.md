# TL Docker Validation Report — Day 1

**Date:** 2026-05-09 | **Scope:** MinDescent submission via `docker/aic_model/Dockerfile`

---

## 1. MinDescent.py — Framework Compatibility: PASS (with one minor item)

`aic_model.aic_model.AicModel` loads a policy by importing the dotted module path, finding the class whose `__name__` equals the last dotted component, instantiating it with `(parent_node)`, and calling `insert_cable(task, get_observation, move_robot, send_feedback)`.

| Check | Result |
|---|---|
| Subclasses `aic_model.policy.Policy` | PASS |
| `__init__(self, parent_node)` calls `super().__init__(parent_node)` | PASS |
| Implements abstract `insert_cable(...) -> bool` | PASS |
| Class name `MinDescent` matches last component of dotted path | PASS |
| Uses only `self.set_pose_target()` for motion (correct interface) | PASS |
| Uses `self.time_now()` / `self.sleep_for()` (sim-time aware) | PASS |
| Reads `obs.controller_state.tcp_pose` — field exists in `ControllerState.msg` | PASS |
| Reads `obs.wrist_wrench.wrench.force.z` — field exists in `Observation.msg` | PASS |
| Returns `bool` | PASS |

**Minor (not a blocker):** `MinDescent.py` imports `JointMotionUpdate` and `TrajectoryGenerationMode` at module level but never uses them. Dead imports from the template; won't cause runtime failure but should be cleaned before Day 2.

---

## 2. Dockerfile Issues

**BLOCKER 1 — `curl` not installed before use (line 4)**

Current: `apt install -y git && curl -fsSL https://pixi.sh/install.sh | bash`

`ros:kilted-ros-core` does not ship `curl`. This RUN layer will fail immediately.

Fix: `apt install -y git curl && curl -fsSL https://pixi.sh/install.sh | bash`

**BLOCKER 2 — CMD runs CheatCode, not MinDescent (line 60)**

Current: `CMD ["--ros-args", "-p", "policy:=aic_example_policies.ros.CheatCode", "-p", "use_sim_time:=true"]`

Fix: `CMD ["--ros-args", "-p", "policy:=aic_example_policies.ros.MinDescent", "-p", "use_sim_time:=true"]`

This is not a build failure but will submit the wrong policy to scoring.

**BLOCKER 3 — Env variable name mismatch: entrypoint uses `AIC_ROUTER_ADDR`, evaluator injects `AIC_MODEL_ROUTER_ADDR`**

The embedded entrypoint script reads `$AIC_ROUTER_ADDR`. The authoritative `docs/custom_dockerfile.md` states the production evaluator sets `AIC_MODEL_ROUTER_ADDR`. When run by the evaluator, `$AIC_ROUTER_ADDR` is empty and the container exits immediately with "AIC_ROUTER_ADDR must be provided."

`docker-compose.yaml` works around this locally with `AIC_ROUTER_ADDR: eval:7447`, masking the bug in local testing.

Fix: rename every `AIC_ROUTER_ADDR` in the entrypoint block to `AIC_MODEL_ROUTER_ADDR`, and update the compose key to match.

**Warning — `pixi.lock` must be committed and in sync**

The build uses `pixi install --locked`. If the lock file is stale relative to `pixi.toml`, the build fails. Verify locally before building: `pixi install --locked`.

**Informational — all COPY paths confirmed present at repo root** (`aic_example_policies`, `aic_model`, `aic_interfaces`, `aic_utils`, `pixi.toml`, `pixi.lock`, `pixi_env_setup.sh`). `.dockerignore` correctly excludes only `.pixi/`.

---

## 3. Exact Commands to Build and Submit

All commands run from `/home/ataub/Repos/aic_v2` after applying the three fixes above.

```bash
# Build
docker compose -f docker/docker-compose.yaml build model

# Local smoke-test (mandatory — failed containers count against daily limit)
docker compose -f docker/docker-compose.yaml up

# Authenticate with ECR (credentials from onboarding email)
aws configure --profile <team_name>
export AWS_PROFILE=<team_name>
aws ecr get-login-password --region us-east-1 \
  | docker login --username AWS --password-stdin \
    973918476471.dkr.ecr.us-east-1.amazonaws.com

# Tag (increment version for each new push — ECR tags are immutable)
docker tag my-solution:v1 \
  973918476471.dkr.ecr.us-east-1.amazonaws.com/aic-team/<team_name>:v1

# Push
docker push 973918476471.dkr.ecr.us-east-1.amazonaws.com/aic-team/<team_name>:v1
```

Then register on the portal: AI for Industry Challenge > Submit > Qualification phase > paste full URI > Submit.

---

## 4. Blockers Summary

| # | Severity | Location | Issue | Fix |
|---|---|---|---|---|
| 1 | BLOCKER (build fails) | Dockerfile line 4 | `curl` missing from apt install | Add `curl` to `apt install -y git curl` |
| 2 | BLOCKER (wrong policy scored) | Dockerfile line 60 | CMD runs CheatCode | Change to `policy:=aic_example_policies.ros.MinDescent` |
| 3 | BLOCKER (container crashes on evaluator) | Dockerfile entrypoint + compose | `AIC_ROUTER_ADDR` vs `AIC_MODEL_ROUTER_ADDR` mismatch | Rename variable throughout entrypoint and compose |
| 4 | Warning | MinDescent.py lines 34-37 | Unused imports | Remove before Day 2 |
| 5 | Warning | pixi.lock | Must be committed and in sync | Run `pixi install --locked` locally to verify |
