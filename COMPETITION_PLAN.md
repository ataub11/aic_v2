# AIC Qualification — Team Plan to ≥150 Points by May 15

**Status:** Day 1 Kickoff | **Target:** 150+ points across 3 trials by May 15 UTC

---

## Executive Summary

**Team:** 1 Tech Lead + 5 Software Engineers + 1 Oversight Lead (7 total)

**Strategy:** Two-track approach with scripted floor (guaranteed) + ML upside (if it beats scripted).
- **Floor track:** Force-compliant descent with contact-driven insertion search. Target: 50+ pts/trial.
- **ML track:** ACT fine-tune on ground-truth demonstrations. Ships only if local eval beats scripted.

**Key insight:** The robot starts within a few cm of the target with known grasp pose. Even without vision, a compliant descent + spiral/4-corner search achieves partial insertion (38–50 pts) + proximity scoring. Grasp calibration is the single highest-leverage technical lever.

**Deadline:** May 15 00:00 UTC = May 14 17:00 PST. **Internal cutoff: May 14 13:00 PST** (8 h buffer).

---

## Team Structure & Ownership

| Role | Owner | Day-1 Deliverable |
|---|---|---|
| **Tech Lead** | TL | Env setup, Day-1 submission, daily ship gate |
| **Oversight Lead** | Oversight | Code review, independent T1 audit, statistical sanity |
| **Insertion (SFP)** | Eng A | MinDescent v0, controller stiffness characterization |
| **Insertion (SC)** | Eng B | Camera reconnaissance, Trial-3 strategy |
| **Grasp Calibration** | Eng C | Visual + tactile plug-tip estimation protocol |
| **Vision / Port Localization** | Eng D | Wrist camera analysis, port detection approach |
| **Platform / Harness** | Eng E | Test infrastructure, sim farm, container, submission |

**Oversight is a checker, not a contributor.** Their value is independence; they sit in standups, review PRs before merge, and co-own the final T1 audit.

---

## Daily Schedule & Submission Cadence

**Submission rule:** 1 submission/day UTC. 6 slots total: May 9–14.
**Ship decision:** Mechanical rule applied daily at 14:30 PST.
- Compute 20-seed × 3-trial local CSV.
- Mechanical rule: ship if `today.mean − today.SE > yesterday.mean`, else re-ship yesterday's tag.
- Both TL and Oversight must concur before human token-holder gets pinged.

| UTC Day | PST | What Ships | Owner | Why |
|---|---|---|---|---|
| **May 9** (today) | today | `MinDescent` v0 — straight descent + force cutoff. T1-clean. | TL | Validates cloud pipeline. Baseline floor. |
| **May 10** | Sat | v1 — XY contact search, no yaw, no grasp calibration | Eng A | First real insertion attempt. |
| **May 11** | Sun | v2 — yaw-aware SFP + SC spiral + grasp calibration v1 | Eng A/B/C | Full stack. Calibration moves floor to partial insertion. |
| **May 12** | Mon | v3 — port localization + refined calibration + retry loop | Eng D/C | Parallel track outputs ship. |
| **May 13** | Tue | v4 hardening pass. **Pre-stage v3.5 fallback in registry.** | All | TL + Oversight do final T1 audit on the Day-14 candidate. |
| **May 14** | Wed 09:00 PST | Best validated image. Code freeze 11:00 PST. Submit 13:00 PST. | TL | Conservative: ship version with highest *lower-bound* (mean − 1 SE), not peak. |

---

## Scoring Path to 150

| Component | Per-trial min | Per-trial stretch | 3-trial ceiling |
|---|---|---|---|
| Tier 1 (validity) | 1 | 1 | 3 |
| Tier 2 (smoothness) | 3 | 6 | 18 |
| Tier 2 (duration) | 6 | 12 | 36 |
| Tier 2 (efficiency) | 3 | 6 | 18 |
| Tier 2 (penalties) | 0 | 0 | 0 |
| Tier 3 (insertion/proximity) | 25–50 | 75 | 225 |
| **Per-trial total** | **38–63** | **100** | **300** |

**Floor (≥150):** 50 pts/trial avg → requires:
- T1 pass (1 pt)
- Tier 2 bonuses (≤12 pts, no penalties)
- Tier 3 partial insertion or proximity (≥37 pts)

**Retry loop is critical:** With 180 s per trial and ~30 s per attempt, 4–5 attempts fit. 50% single-attempt success → ~94% over 4 attempts. Worth 15–20 points expected gain.

---

## Day 1 Concrete Actions

### For TL:
1. **Env setup:** Bring up eval container (`distrobox enter -r aic_eval`); verify Pixi workspace.
2. **MinDescent build & push:** Package MinDescent.py from `aic_example_policies/ros/` into a Docker image. Run local T1 audit (lifecycle compliance checklist below). Push to registry.
3. **Coordinate submission:** Hand image tag to human token-holder for upload to cloud by 23:00 PST.

### For Eng A:
1. **Controller stiffness characterization:** Command MinDescent descent into a known hard surface (task board top). Log commanded TCP Z vs. actual TCP Z vs. wrench Z. Determine effective compliance.
2. **Day-1 retrospective:** Send 1-paragraph summary to TL: "At 5 mm/s, stiffness is X, no force spike; safe to use as baseline" or "stiffness is very high; force spike at Y cm → lower speed in v1."

### For Eng B:
1. **Camera reconnaissance:** With `ground_truth:=true`, run MinDescent locally; record center, left, right wrist camera images at task start for all 3 trials. Write a 1-page report: "Port visible? Plug visible? What detection approach is feasible?"

### For Eng C & D:
1. **Plan writing:** Jointly outline the grasp calibration + port localization approach in a 2-page design doc. No code yet; just the approach.

### For Eng E:
1. **Harness skeleton:** Build a Python script `seed_sweep.py` that takes a policy module name and N and emits a CSV of per-trial scores. Validate against `WaveArm` (should score ~0 Tier 3) and ideally `CheatCode` (should score ~75 Tier 3, but requires `ground_truth:=true`).

### For Oversight:
1. **T1 audit checklist:** Co-author a checklist with TL. Review MinDescent.py against the checklist.

### For all:
1. **Baseline measurements:** Run `MinDescent`, `WaveArm`, and `RunACT` (no GT) once each on the workspace machine. Record actual scores. Ping TL with results.

---

## Risk Register (Brief)

| # | Risk | Mitigation |
|---|---|---|
| 1 | T1 lifecycle violation → 0 pts | Two independent audits (TL + Oversight) per shipped image. Reuse `aic_model` framework. |
| 2 | Grasp jitter (±2 mm, ±0.04 rad) prevents insertion | Visual + tactile + hardcoded fallback calibration. Target ±0.5 mm at-hand estimate. |
| 3 | SFP yaw misalignment | Contact-driven 4-corner probe + yaw wiggle, not circular spiral. |
| 4 | Off-limit collision (−24 pts) | Hard Cartesian + joint-space safety envelope. Clamp every command. |
| 5 | Cloud eval differs from local | Daily real submissions starting today surface this with 5 days to react. |
| 6 | Day 14 registry/build hiccup | Day 13 pre-staged fallback image in registry. Mechanical rollback if needed. |
| 7 | Ship-noise from seed variance | Statistical decision rule on 20-seed sweep; log every decision. |
| 8 | ML track cannibalizes floor team | ML is 1 person (Eng D post-Day-3 or whoever finishes early). Floor team is 4 (Eng A/B/C/E). |

---

## Score Model (Calibrated)

| Strategy stage | Per-trial mean | 3-trial total |
|---|---|---|
| Day 1: MinDescent v0 (straight descent) | 5–25 | 15–75 |
| Day 2: v1 (contact search, no calibration) | 20–35 | 60–105 |
| Day 3: v3 (full stack, single attempt) | 45–65 | 135–195 |
| **Day 3: v3 + retry loop (4 attempts)** | **55–75** | **165–225** |
| Day 4/5: hardened | 60–85 | 180–255 |

**The retry loop is the insurance policy.** Without it, we are on the edge. With it, the floor is robust.

---

## Communication Protocol

- **Daily 09:00 PST standup:** 15 min. Each owner: yesterday's delta, today's deliverable, blockers.
- **Daily 14:00 PST ship decision:** TL prepares CSV. Oversight independently verifies the decision rule. Both ping human token-holder at 14:30 PST with one message: `[ship/skip] | yesterday X.X ± Y.Y | today X.X ± Y.Y | image <tag> | TL+Oversight concur`.
- **Daily 17:00 PST end-of-day review:** Oversight chairs. 20 min. Watch one failed run on video; categorize. Tomorrow's priorities set by failure data.
- **Async PR review:** Oversight reviews every merge to the submission branch before it ships.

---

## What we need from the human in the loop

1. **Confirm kickoff:** Are we starting Day 1 actions now?
2. **Daily submission approval:** One message/day at ~14:30 PST. Reply `ship` or `skip` in 30 seconds.
3. **Backup token holder:** If you're unavailable on May 14, who else has the submission token?
4. **Headcount confirmation:** Do we have Eng A–E and Oversight, or is the team smaller? (Affects task allocation.)

---

## Appendix: T1 Lifecycle Audit Checklist

**Minimum requirements per Rule §4:**
- [ ] Node name is `aic_model` and discoverable within 30 s.
- [ ] Starts in `unconfigured` state; no publishers to robot control topics in this state.
- [ ] Transition to `configured` succeeds within 60 s. No publishers in this state.
- [ ] `/insert_cable` action server rejects goals in `configured`.
- [ ] Transition to `active` succeeds within 60 s.
- [ ] `/insert_cable` action server accepts goals and publishes feedback in `active`.
- [ ] Goals must complete within `time_limit` (180 s per sample config).
- [ ] `deactivate` transition succeeds within 60 s, returns to `configured`.
- [ ] `cleanup` transition succeeds within 60 s, returns to `unconfigured`.
- [ ] `shutdown` transition succeeds within 60 s. No publishers in this state.
- [ ] No robot command publishers remain after shutdown.

**Checklist owners:** TL (primary), Oversight (secondary). Both must sign off before a submission ships.

---

## Next Steps

1. **TL:** Confirm this plan with the team. Any changes before Day 1 launch?
2. **All:** Block out calendars for standups (09:00, 14:00, 17:00 PST daily).
3. **Eng E:** Start building seed_sweep.py harness in parallel with TL's container work.
4. **TL:** When ready, ping the human in the loop: "Ready to launch Day 1. Confirm?"

---

**Plan authored:** May 9, 2026 PST | **Branch:** `claude/setup-competition-framework-OBzRQ`
