# TL Submission Checklist — Day 5 (May 13, 2026)

**Image tag:** `my-solution:v3`
**Target submit time:** 23:00 PST
**Ship decision:** 14:30 PST with Oversight

---

## Pre-Flight (complete before build)

- [ ] **Oversight Day 5 delta audit signed.** Confirm `day5_outputs/Oversight_delta_audit_day5.md` has Oversight sign-off on the Day 5 delta (SC yaw correction in ANT.py, deadline parameters in vision_utils.py). This is a hard gate — do not build without it.
- [ ] **corrected_hover_z still positive.** Quick sanity check that Eng C's sign fix from Day 4 is intact. Grep for the corrected formula and confirm the return value is a positive Z offset (toward the board).
  ```bash
  grep -n "corrected_hover_z\|return port_z" aic_example_policies/aic_example_policies/ros/grasp_calibration.py
  ```
  The return at `grasp_calibration.py:151` must be `port_z + base_hover_m + self._dz` (all additive — positive result). If the sign has regressed, do not proceed.
- [ ] **`yesterday.mean` recorded.** Get Day 4 sweep baseline from Eng E. Record value here before running the Day 5 sweep: `yesterday.mean = _______ ± _______ SE`.
- [ ] **TL T1 co-sign completed.** Sign the T1 audit entry for May 12 (ANT v3 / Day 5 delta) in `COMPETITION_PLAN.md` sign-off table. (Day 4 entries for May 10 and May 11 are already signed — carry forward, no action needed.)

---

## Step 1 — Docker Build

Build image `my-solution:v3` with the Day 5 changes (SC yaw correction, deadline parameters).

```bash
docker compose -f docker/docker-compose.yaml build model
docker tag aic_model:latest my-solution:v3
```

- [ ] Build exits 0 with no errors.
- [ ] Confirm image digest recorded: `docker inspect my-solution:v3 --format='{{.Id}}'`

---

## Step 2 — Smoke Test

Launch the container and verify the vision pipeline ran end-to-end.

```bash
docker compose -f docker/docker-compose.yaml up
```

### Required log lines — both must be present on every trial

- [ ] `[vision] servo refined XY` — confirms `visual_servo_loop` ran at least one refinement step and the deadline parameter did not short-circuit the loop prematurely.
- [ ] `[attempt X/4] yaw_diag:` — confirms the yaw diagnostic is emitting on each attempt (where X is 1–4).

**If either line is missing:** do not push. Diagnose before proceeding.

### SC trial (Trial 3) — NEW v3 log line to watch for

On the SC trial specifically, look for the yaw correction log line introduced in Day 5:

```
[attempt X/4] SC yaw correction: err=<N>° → correcting before descent
```

- [ ] If this line **is present**: yaw correction executed. Confirm the reported `err` value is non-zero and reasonable (e.g. 2–15°). This is the expected path.
- [ ] If this line **is absent** on Trial 3: the correction either was not reached (vision pre-pass failed before the yaw check) or the yaw error was below the correction threshold. This is not necessarily a bug — record the absence and the observed yaw diagnostic value here before deciding whether to proceed:
  - Observed `yaw_diag` value on Trial 3: `_______°`
  - Decision: `[ ] within threshold — proceed` / `[ ] unexpected — hold for diagnosis`

### Additional smoke checks

- [ ] Container enters `active` lifecycle state cleanly (no T1 errors in logs).
- [ ] `/insert_cable` action server accepts a goal and publishes at least one feedback message.
- [ ] No off-limit collision warnings in logs.
- [ ] `move_to_hover` and `visual_servo_loop` deadline paths do not fire prematurely (no `deadline exceeded` log lines during a nominal run with adequate time remaining).

---

## Step 3 — ECR Push

Tag and push `:v3` to the competition registry.

```bash
# Authenticate (if session expired)
aws ecr get-login-password --region <region> | docker login --username AWS --password-stdin <registry>

docker tag my-solution:v3 <registry>/my-solution:v3
docker push <registry>/my-solution:v3
```

- [ ] Push completes without error.
- [ ] Confirm image is visible in registry (check digest matches local).
- [ ] Record ECR image URI + digest: `_________________________________________________`

---

## Step 4 — Portal Submit

- [ ] Log in to competition portal.
- [ ] Select image tag `:v3` from registry.
- [ ] Submit and record submission ID: `_________________________________________________`
- [ ] Confirm portal shows submission as "received" / "queued".
- [ ] Ping the team with: `[submit] Day 5 | my-solution:v3 | submission ID <id> | TL+Oversight concur`

---

## Post-Submit

- [ ] Archive this checklist (completed copy) in `day5_outputs/`.
- [ ] Update `COMPETITION_PLAN.md` — add submission ID and result when scores are available.
- [ ] Create `day5_outputs/ship_decision_day5.txt` with today's sweep result and ship decision rationale.

---

**Checklist owner:** TL
**Required co-sign before Step 3:** Oversight (Day 5 delta T1 audit in `day5_outputs/Oversight_delta_audit_day5.md`)
