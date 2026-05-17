#!/usr/bin/env bash
# submit.sh — Build, verify, tag, and push the ANT policy image to the AIC ECR registry.
#
# Usage:
#   ./submit.sh <tag> [--skip-verify]
#
#   <tag>            Required. Version tag, e.g. combined_v7, combined_v8.
#   --skip-verify    Skip local docker compose up verification step.
#
# Prerequisites:
#   - AWS CLI installed
#   - AWS profile 'ant_aic' configured (aws configure --profile ant_aic)
#   - Docker running

set -euo pipefail

# ── Configuration ──────────────────────────────────────────────────────────────
TEAM_NAME="ant"
ECR_REGISTRY="973918476471.dkr.ecr.us-east-1.amazonaws.com"
AWS_PROFILE="ant"
AWS_REGION="us-east-1"
LOCAL_IMAGE="my-solution"
DOCKER_COMPOSE_FILE="docker/docker-compose.yaml"

# ── Argument parsing ────────────────────────────────────────────────────────────
TAG="${1:-}"
SKIP_VERIFY=false
for arg in "$@"; do
  [[ "$arg" == "--skip-verify" ]] && SKIP_VERIFY=true
done

if [[ -z "$TAG" ]]; then
  echo "Error: version tag required. Usage: ./submit.sh <tag> [--skip-verify]"
  exit 1
fi

LOCAL_TAGGED="${LOCAL_IMAGE}:${TAG}"
REMOTE_IMAGE="${ECR_REGISTRY}/aic-team/${TEAM_NAME}:${TAG}"

# ── Step 1: Build the image ────────────────────────────────────────────────────
echo ""
echo "=== Step 1: Building image ${LOCAL_TAGGED} ==="
sed -i "s|image: my-solution:.*|image: ${LOCAL_TAGGED}|" "$DOCKER_COMPOSE_FILE"

GIT_SHA="$(git rev-parse --short HEAD 2>/dev/null || echo unknown)"
if [[ "$GIT_SHA" != "unknown" ]] && ! git diff --quiet HEAD 2>/dev/null; then
  GIT_SHA="${GIT_SHA}-dirty"
fi
if [[ "$GIT_SHA" == "unknown" ]]; then
  echo "Error: git rev-parse failed — refusing to ship a build_version=unknown image."
  exit 1
fi
export BUILD_VERSION="${TAG}-${GIT_SHA}"
echo "BUILD_VERSION=${BUILD_VERSION}"

docker image rm "${LOCAL_TAGGED}" >/dev/null 2>&1 || true
docker compose -f "$DOCKER_COMPOSE_FILE" build --no-cache --pull model

# Verify BUILD_VERSION baked into the image.
BAKED_VERSION="$(docker image inspect "${LOCAL_TAGGED}" \
  --format '{{range .Config.Env}}{{println .}}{{end}}' \
  | awk -F= '/^ANT_BUILD_VERSION=/ {print $2}')"
echo "Baked ANT_BUILD_VERSION=${BAKED_VERSION}"
if [[ "$BAKED_VERSION" != "$BUILD_VERSION" ]]; then
  echo "Error: image baked with ANT_BUILD_VERSION='${BAKED_VERSION}', expected '${BUILD_VERSION}'."
  exit 1
fi

# ── Step 1b: Runtime verification (image content check) ────────────────────────
echo ""
echo "=== Step 1b: Runtime verification (image content check) ==="

VERIFY_SCRIPT=$(cat <<'SCRIPT_END'
set -e
FAIL=0

# Markers that identify the combined_v4 codebase.
ANT_MARKERS=(
  "DESCENT_SPEED_M_S    = 0.008"    # 8 mm/s descent (Run 28)
  "Phase 4: Hold with lateral monitoring"  # Phase 4 marker
  "SPIRAL_MAX_RADIUS_M  = 0.060"    # 60 mm spiral radius
  "_attempt_insertion"               # retry harness (v2+)
  "_spiral_scan"                     # spiral search helper (v5+)
)

ANT_FILES=$(find /ws_aic -name "ANT.py" -path "*/ant_policy_node/*" 2>/dev/null | sort)

if [[ -z "$ANT_FILES" ]]; then
  echo "✗ MISSING: ANT.py not found anywhere under /ws_aic"
  FAIL=1
fi

for f in $ANT_FILES; do
  for m in "${ANT_MARKERS[@]}"; do
    if grep -qF -e "$m" "$f" 2>/dev/null; then
      echo "✓ ANT.py [$f]: $m"
    else
      echo "✗ MISSING: ANT.py [$f] lacks marker: $m"
      FAIL=1
    fi
  done
done

exit $FAIL
SCRIPT_END
)

VERIFY_OUTPUT=$(docker run --rm --entrypoint /bin/bash \
  "${LOCAL_TAGGED}" -c "$VERIFY_SCRIPT" 2>&1) && VERIFY_EXIT=0 || VERIFY_EXIT=$?

echo "$VERIFY_OUTPUT"

if [[ "$VERIFY_EXIT" -ne 0 ]]; then
  echo ""
  echo "✗ FATAL: image content verification failed. Aborting push."
  exit 1
fi
echo "✓ All image content markers verified — safe to push."

# ── Step 2: Verify locally ─────────────────────────────────────────────────────
if [[ "$SKIP_VERIFY" == "false" ]]; then
  echo ""
  echo "=== Step 2: Verify locally (docker compose up — Ctrl+C to stop) ==="
  echo "Check that the ANT policy node starts and connects to the eval service."
  echo "Press Ctrl+C when satisfied."
  docker compose -f "$DOCKER_COMPOSE_FILE" up || true
  echo ""
  read -rp "Did the policy node start successfully? [y/N] " confirm
  if [[ "${confirm,,}" != "y" ]]; then
    echo "Aborting. Fix the issue and re-run."
    exit 1
  fi
else
  echo ""
  echo "=== Step 2: Local verification SKIPPED (--skip-verify) ==="
fi

# ── Step 3: Authenticate with the registry ─────────────────────────────────────
echo ""
echo "=== Step 3: Authenticating with ECR ==="
export AWS_PROFILE
aws ecr get-login-password --region "$AWS_REGION" \
  | docker login --username AWS --password-stdin "$ECR_REGISTRY"

# ── Step 4: Tag ────────────────────────────────────────────────────────────────
echo ""
echo "=== Step 4: Tagging ${LOCAL_TAGGED} → ${REMOTE_IMAGE} ==="
docker tag "${LOCAL_TAGGED}" "${REMOTE_IMAGE}"

# ── Step 5: Push ───────────────────────────────────────────────────────────────
echo ""
echo "=== Step 5: Pushing to ECR ==="
docker push "${REMOTE_IMAGE}"

# ── Done ───────────────────────────────────────────────────────────────────────
echo ""
echo "======================================================================"
echo "  Image pushed successfully:"
echo "  ${REMOTE_IMAGE}"
echo ""
echo "  Next steps:"
echo "  1. Log in to the submission portal."
echo "  2. Go to AI for Industry Challenge → Submit → Qualification phase."
echo "  3. Paste the Image URI above into the 'OCI Image' field and click Submit."
echo "  4. Monitor status at My Submissions (takes 5–15 min)."
echo "======================================================================"
