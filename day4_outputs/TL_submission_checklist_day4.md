# TL Submission Checklist — Day 4 (May 12, 2026)

**Image tag:** `my-solution:v2`
**Target submit time:** 23:00 PST
**Ship decision:** 14:30 PST with Oversight

---

## Pre-Flight (complete before build)

- [ ] **Oversight delta T1 audit signed.** Confirm `day4_outputs/Oversight_delta_audit_day4.md` has Oversight sign-off on the Day 4 delta (corrected_hover_z fix, servo loop wiring, SC ROI mask, yaw diagnostic). This is a hard gate — do not build without it.
- [ ] **corrected_hover_z fix verified.** Confirm Eng C's sign fix is present in `aic_example_policies/ros/grasp_calibration.py`. Quick check: `corrected_hover_z()` must return a positive Z offset (toward the board). Unit test or grep for the corrected sign.
- [ ] **`yesterday.mean` recorded.** Get Day 3 sweep baseline from Eng E (`day4_outputs/EngE_sweep_plan_day4.md`). Record value here before running the Day 4 sweep: `yesterday.mean = _______ ± _______ SE`.
- [ ] **TL T1 co-sign completed.** Sign the T1 audit entries for May 10 (ANT v1.1) and May 11 (ANT v2) in `COMPETITION_PLAN.md` sign-off table. Both are PENDING as of Day 4 start.

---

## Step 1 — Docker Build

Build image `my-solution:v2` using the same Dockerfile, new code.

```bash
docker compose -f docker/docker-compose.yaml build model
docker tag aic_model:latest my-solution:v2
```

- [ ] Build exits 0 with no errors.
- [ ] Confirm image digest recorded: `docker inspect my-solution:v2 --format='{{.Id}}'`

---

## Step 2 — Smoke Test

Launch the container and verify the vision pipeline ran end-to-end.

```bash
docker compose -f docker/docker-compose.yaml up
```

Check policy logs for both of these strings — **both must be present**:

- [ ] `[vision] hover settle complete` — confirms `move_to_hover()` executed and the hover Z offset (corrected) was applied.
- [ ] `[vision] servo refined XY` — confirms the visual servo loop ran at least one refinement step.

**If either log line is missing:** do not push. Diagnose and fix before proceeding.

> **corrected_hover_z propagation check:** If the logs show `hover_z_offset` as a negative value, the corrected_hover_z sign fix did not propagate into the image. Rebuild the image (`docker compose build --no-cache model`) before pushing.

- [ ] Container enters `active` lifecycle state cleanly (no T1 errors in logs).
- [ ] `/insert_cable` action server accepts a goal and publishes at least one feedback message.
- [ ] No off-limit collision warnings in logs.

---

## Step 3 — ECR Push

Tag and push `:v2` to the competition registry.

```bash
# Authenticate (if session expired)
aws ecr get-login-password --region <region> | docker login --username AWS --password-stdin <registry>

docker tag my-solution:v2 <registry>/my-solution:v2
docker push <registry>/my-solution:v2
```

- [ ] Push completes without error.
- [ ] Confirm image is visible in registry (check digest matches local).
- [ ] Record ECR image URI + digest: `_________________________________________________`

---

## Step 4 — Portal Submit

- [ ] Log in to competition portal.
- [ ] Select image tag `:v2` from registry.
- [ ] Submit and record submission ID: `_________________________________________________`
- [ ] Confirm portal shows submission as "received" / "queued".
- [ ] Ping the team with: `[submit] Day 4 | my-solution:v2 | submission ID <id> | TL+Oversight concur`

---

## Post-Submit

- [ ] Archive this checklist (completed copy) in `day4_outputs/`.
- [ ] Update `COMPETITION_PLAN.md` — add submission ID and result when scores are available.
- [ ] Update `day3_outputs/ship_decision.txt` (or create `day4_outputs/ship_decision_day4.txt`) with today's sweep result and decision.

---

**Checklist owner:** TL
**Required co-sign before Step 3:** Oversight (delta T1 audit in `day4_outputs/Oversight_delta_audit_day4.md`)
