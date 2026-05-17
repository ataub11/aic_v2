# TL Submission Checklist — Day 6 (2026-05-10)

**Image tag:** `my-solution:v4`
**Target submit time:** tonight before code freeze
**Ship decision gate:** Oversight Day 6 audit signed (day6_outputs/Oversight_delta_audit_day6.md — SIGNED 2026-05-10)

---

## Day 6 Changes Summary (on top of v3 baseline)

Legal changes only (all illegal `/scoring/tf` code reverted):

1. `aic_model.py`: direct `/center_camera/image_raw` subscription (`_center_image_direct`)
2. `aic_model.py`: `set_target_mode` async fix with 5s timeout (deadlock prevention)
3. `aic_model.py`: proper `on_shutdown` cleanup for new subscriptions
4. `ANT.py`: vision pre-pass falls back to `_center_image_direct` if `obs.center_image` is None
5. `ANT.py`: `_calib.corrected_xy()` applied to backprojected port position (Bug 2 fix — ~15mm systematic miss)
6. `ANT.py`: `_calib.corrected_xy()` applied to servo result (Bug 2 fix continuation)
7. `vision_utils.py`: `visual_servo_loop` obs None guard + `_center_image_direct` fallback (Bug 1 fix)
8. `ANT.py`: `SEARCH_STEP_PERIOD_S` 0.1 → 0.15 (jerk reduction)
9. `ANT.py`: Phase 1 post-contact dwell (5×0.05s) and Phase 3 pre-insert dwell (3×0.05s)

---

## Pre-Flight (complete before build)

- [x] **Oversight Day 6 delta audit signed.** `day6_outputs/Oversight_delta_audit_day6.md` — SIGNED 2026-05-10. Covers Changes 1–8. Hard gate satisfied.
- [x] **No illegal topics.** Grep confirms: no `/scoring`, `/gazebo`, `/gz_server` namespace access.
- [x] **`corrected_hover_z` sign correct.** Returns `port_z + base_hover_m + dz` (all additive). Confirmed in `grasp_calibration.py:163`.
- [x] **`corrected_xy` applied in two locations.** ANT.py lines 556 and 607 both call `_calib.corrected_xy(...)`.
- [x] **Servo fallback present.** `vision_utils.py` servo loop now guards `obs is None` and falls back to `_parent_node._center_image_direct`.

---

## Step 1 — Docker Build

```bash
# Run from /home/ataub/Repos/aic_v2
! docker compose -f docker/docker-compose.yaml build model
```

- [ ] Build exits 0 with no errors.
- [ ] Record image digest: `docker inspect my-solution:v4 --format='{{.Id}}'` → `___________`

---

## Step 2 — Lightweight Smoke Check (workstation-safe — no Gazebo)

```bash
# Verify imports and policy load (will fail at Zenoh connect — that is expected)
! docker run --rm my-solution:v4 2>&1 | head -30
```

**Required log lines:**
- [ ] `Loading policy module: aic_example_policies.ros.ANT` — policy module found
- [ ] `Using policy: ANT` — class resolved
- [ ] `ANT.__init__()` — policy instantiated
- [ ] No `ImportError`, `ModuleNotFoundError`, or `AttributeError` before Zenoh failure

**Do not proceed if any import error appears.**

---

## Step 3 — ECR Authentication

```bash
# Requires credentials from onboarding email
! aws configure --profile <team_slug>
# Enter: Access Key ID, Secret Access Key, region=us-east-1, output=json

! export AWS_PROFILE=<team_slug>

! aws ecr get-login-password --region us-east-1 \
    | docker login --username AWS --password-stdin \
      973918476471.dkr.ecr.us-east-1.amazonaws.com
```

- [ ] `Login Succeeded` printed. If not: re-run `aws configure` with correct credentials.
- [ ] Note: ECR tokens expire after 12h. Re-authenticate if needed.

---

## Step 4 — Tag and Push

```bash
! docker tag my-solution:v4 \
    973918476471.dkr.ecr.us-east-1.amazonaws.com/aic-team/<team_slug>:v4

! docker push \
    973918476471.dkr.ecr.us-east-1.amazonaws.com/aic-team/<team_slug>:v4
```

- [ ] Push completes without error.
- [ ] **Note:** ECR tags are immutable. If `:v4` already exists in registry, use `:v4b` or `:v4-fix1`.
- [ ] Record full URI + digest: `___________________________________________________`

---

## Step 5 — Portal Submission

1. Log in to competition portal.
2. Navigate to `AI for Industry Challenge` → `Submit`.
3. Select phase: `Qualification`.
4. Paste URI: `973918476471.dkr.ecr.us-east-1.amazonaws.com/aic-team/<team_slug>:v4`
5. Click `Submit`.

- [ ] Portal shows submission as `Submitted` → `Queued`.
- [ ] Record submission ID: `___________________________________________________`
- [ ] Results expected in 5–15 minutes (monitor `My Submissions` page).

---

## Step 6 — Monitor Results

**Target scores per trial:**
- T1: 1 pt (guaranteed if lifecycle works)
- T3: 38–75 pts (partial or full insertion — Bug 2 fix should unlock this)
- T2: ~4–8 pts (smoothness + efficiency, gated on T3 > 0)
- **Per-trial target: 43–84 pts → Total: 130–252 pts**

**Log lines to watch for in portal (if logs are accessible):**
- `[vision] image source=direct` — confirms camera sync bypass active
- `[vision] detected port at pixel (X, Y)` — Hough found port
- `[vision] port XY overridden: (X, Y)` — backprojection succeeded + corrected_xy applied
- `[attempt 1/4] contact z=` — Phase 1 found the board surface
- `[attempt 1/4] port found` — Phase 2 force-drop located port opening
- `[attempt 1/4] done. found_port=True insert=Xmm` — insertion depth

**If T3 = 0:** plug is not reaching the port. Check `[hover] tcp z refreshed` value — should be ~1.19-1.20m for SFP.

---

## Post-Submit

- [ ] Update `COMPETITION_PLAN.md` with submission ID and score when available.
- [ ] File `day6_outputs/ship_decision_day6.txt` with score and decision rationale.
- [ ] Ping team: `[submit] Day 6 | my-solution:v4 | submission ID <id> | TL+Oversight concur`

---

**Checklist owner:** TL
**Required co-sign before Step 4:** Oversight — SATISFIED (Day 6 audit signed 2026-05-10)
