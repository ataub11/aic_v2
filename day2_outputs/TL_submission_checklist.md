# TL Submission Checklist — Day 2 (2026-05-10)
**Author:** Tech Lead | **Competition:** AIC | **Image tag:** `my-solution:v1`

This runbook covers the full pipeline: Docker build → local smoke-test → ECR push → portal submission. Execute steps in order. Do not proceed to the next step if the current step fails.

---

## Pre-flight

| Check | Expected |
|---|---|
| `Oversight_T1_audit.md` TL sign-off | `SIGNED 2026-05-10` |
| Working directory | `/home/ataub/Repos/aic_v2` |
| Docker daemon running | `docker info` exits 0 |
| AWS CLI configured | `aws sts get-caller-identity` returns your account ID |
| ECR repo exists | `aws ecr describe-repositories --repository-names <team_name>` exits 0 |

---

## Step 1 — Docker Build

### Command
```bash
docker build \
  -f docker/aic_model/Dockerfile \
  -t my-solution:v1 \
  --build-arg BUILDKIT_INLINE_CACHE=1 \
  .
```

Run from the repo root (`/home/ataub/Repos/aic_v2`). BuildKit must be enabled (set `DOCKER_BUILDKIT=1` if not already default).

### What to verify
- Build exits with `Successfully tagged my-solution:v1` (exit code 0).
- No `ERROR` or `failed to solve` lines in output.
- Image is present: `docker images my-solution:v1` shows the image with a recent `CREATED` timestamp.

### If it fails
- **`curl` not found / apt errors:** Base image network issue or layer cache corruption. Run `docker system prune --filter until=24h` and retry.
- **`pixi install` fails:** Check `pixi.lock` is committed and up to date (`git status docker/`). If the lock file changed, re-lock locally and rebuild.
- **`COPY` path not found:** Confirm all source directories (`aic_model`, `aic_interfaces`, `aic_utils`, `aic_example_policies`, `pixi.toml`, `pixi.lock`, `pixi_env_setup.sh`) exist under the repo root's `docker/aic_model/` context path.

---

## Step 2 — Local Smoke-Test (docker-compose)

### Command
```bash
docker compose -f docker/docker-compose.yaml up --abort-on-container-exit
```

This spins up both the `eval` and `model` services on an isolated internal network.

### What to verify
- `model` service starts and prints: `ZENOH_CONFIG_OVERRIDE=connect/endpoints=["tcp/eval:7447"]...`
- `model` container does NOT exit with a non-zero code within the first 30 seconds.
- `AIC_MODEL_ROUTER_ADDR` is present and set to `eval:7447` (visible in compose logs or `docker inspect`).
- Policy line in model logs confirms `policy:=aic_example_policies.ros.ANT`.
- The `eval` service reaches the `ACTIVE` lifecycle state (watch for `[aic_engine]` log lines indicating it accepted the model).
- A T1 task goal is dispatched and the model returns a result (SUCCESS or ABORT — either means the action server is reachable).

### If it fails
- **`AIC_MODEL_ROUTER_ADDR` missing / empty:** Confirm `environment:` block in `docker-compose.yaml` sets `AIC_MODEL_ROUTER_ADDR: eval:7447`. The entrypoint will print `AIC_MODEL_ROUTER_ADDR must be provided` and exit 1 if absent.
- **Zenoh connection refused:** The `eval` router starts after the `model` container connects. `ZENOH_ROUTER_CHECK_ATTEMPTS: -1` in compose retries indefinitely — wait up to 60 s. If it still fails, check that the `default` network is `internal: true` and both services are on it.
- **Policy not found (`aic_example_policies.ros.ANT`):** Verify `aic_example_policies` package is correctly COPYed in the Dockerfile and built by pixi. Check `docker run --rm my-solution:v1 pixi run python -c "import aic_example_policies.ros.ANT"`.
- **`eval` image pull failure:** If using the pre-built `ghcr.io/intrinsic-dev/aic/aic_eval` image, ensure you are logged in: `docker login ghcr.io`.

Tear down after verification: `docker compose -f docker/docker-compose.yaml down`.

---

## Step 3 — Tag and Push to ECR

### Commands
```bash
# Authenticate Docker to ECR
aws ecr get-login-password --region <aws_region> \
  | docker login --username AWS --password-stdin \
    <aws_account_id>.dkr.ecr.<aws_region>.amazonaws.com

# Tag
docker tag my-solution:v1 \
  <aws_account_id>.dkr.ecr.<aws_region>.amazonaws.com/<team_name>:v1

# Push
docker push \
  <aws_account_id>.dkr.ecr.<aws_region>.amazonaws.com/<team_name>:v1
```

Replace `<aws_region>`, `<aws_account_id>`, and `<team_name>` with your actual values.

### What to verify
- `docker login` prints `Login Succeeded`.
- `docker push` completes all layers with `Pushed` or `Layer already exists`.
- Confirm the image digest in ECR:
  ```bash
  aws ecr describe-images \
    --repository-name <team_name> \
    --image-ids imageTag=v1 \
    --query 'imageDetails[0].{digest:imageDigest,pushed:imagePushedAt}'
  ```
  Record the `digest` value — you will need it for the portal submission.

### If it fails
- **`not authorized` / 401:** Re-run the `aws ecr get-login-password` login command. Tokens expire after 12 hours.
- **`no basic auth credentials`:** Ensure the `docker login` command succeeded before pushing.
- **Slow push / timeout:** Large layers (ROS base) may take several minutes on first push. Subsequent pushes reuse cached layers. If it times out, retry `docker push` — it resumes from the last layer.
- **ECR repo does not exist:** `aws ecr create-repository --repository-name <team_name> --region <aws_region>`.

---

## Step 4 — Portal Submission

### Steps
1. Log in to the AIC competition portal with your team credentials.
2. Navigate to **Day 2 Submission** (or **May 10 Round**).
3. Enter the full ECR image URI:
   ```
   <aws_account_id>.dkr.ecr.<aws_region>.amazonaws.com/<team_name>:v1
   ```
4. Paste the image digest recorded in Step 3 into the digest / checksum field (if required).
5. Select task: **ANT v1** (confirm this matches the CMD policy `aic_example_policies.ros.ANT`).
6. Click **Submit** and wait for the portal to acknowledge receipt (status changes to `Queued` or `Accepted`).
7. Screenshot or save the submission confirmation ID.

### What to verify
- Portal shows submission status `Queued` or `Accepted` within 5 minutes.
- Submission record shows the correct image tag (`v1`) and team name.
- Confirmation email received (if portal sends one).

### If it fails
- **Portal rejects image URI:** Double-check the ECR URI format — no trailing slash, correct region, correct account ID.
- **Digest mismatch:** Re-run the `aws ecr describe-images` command to get the current digest and re-enter it.
- **Portal login issues:** Contact AIC support with your team name and the submission window deadline.
- **Submission window closed:** If the deadline has passed, escalate immediately to the organizer via the official support channel — do not attempt to submit outside the window without confirmation.

---

## Post-Submission

| Action | Owner | Done? |
|---|---|---|
| Save portal confirmation ID in `day2_outputs/` | TL | [ ] |
| Notify team in Slack / comms channel | TL | [ ] |
| File Day 2 runtime issues in issue tracker | Eng A | [ ] |
| Schedule Day 2 debrief (end of day) | TL | [ ] |

---

## Quick Reference — Known-Good Config Snapshot

| Parameter | Value |
|---|---|
| Base image | `docker.io/library/ros:kilted-ros-core` |
| Policy | `aic_example_policies.ros.ANT` |
| RMW | `rmw_zenoh_cpp` |
| Router addr (compose) | `eval:7447` (env var `AIC_MODEL_ROUTER_ADDR`) |
| `curl` in image | Yes (Dockerfile line 4) |
| Network mode | `internal: true` Docker network |
| T1 audit | All 11 items PASS — TL SIGNED 2026-05-10 |
