# Oversight Review — seed_sweep.py Ship Decision Metric
**Reviewer:** Oversight Lead | **Date:** 2026-05-10 | **Subject:** `seed_sweep.py` (repo root)

---

## 1. What the Script Does

`seed_sweep.py` runs the AIC evaluation stack over N seeds, each producing 3 trial scores. It pools all `3N` `total` scores into a single list, computes a mean and standard error (SE), and applies the ship decision rule:

```
SHIP if: today.mean - today.SE > yesterday.mean
```

The `compute_stats` function (`seed_sweep.py:219–227`) performs the arithmetic. The summary printout (`seed_sweep.py:283–292`) displays the metric.

---

## 2. Mean Computation

**Code:** `seed_sweep.py:223–224`

```python
mean = sum(totals) / n
variance = sum((x - mean) ** 2 for x in totals) / n if n > 1 else 0.0
```

**Finding:** The mean is computed correctly as the arithmetic mean of all pooled trial scores. No issue here.

---

## 3. Variance and Standard Error Computation

### 3a. Population vs. Sample Variance

The variance formula divides by `n`, not `n - 1`:

```python
variance = sum((x - mean) ** 2 for x in totals) / n
```

This computes the **population variance** (MLE estimator), not the **sample variance** (unbiased estimator, denominator `n - 1`). For the purpose of estimating the SE of the mean from a finite sample — which is what this metric uses — the unbiased sample variance with denominator `n - 1` is the standard choice.

**Effect:** With `n = 60` (20 seeds × 3 trials), the bias is `n / (n-1) = 60/59 ≈ 1.7%`. The population SE is `~0.84×` the sample SE. This systematically **understates** the true uncertainty, making `mean - SE` slightly larger than it should be. The ship bar is therefore slightly easier to clear than intended — the metric is optimistic by a small but non-zero amount.

**Recommendation:** Change divisor to `n - 1` for an unbiased SE:

```python
variance = sum((x - mean) ** 2 for x in totals) / (n - 1) if n > 1 else 0.0
```

At `n = 60` the correction is small (~0.8%). At small `n` (e.g., 5 seeds × 3 = 15 trials) the bias reaches ~7%, which is material.

### 3b. SE Formula

```python
se = std / math.sqrt(n)
```

This is the standard formula for SE of the mean, and it is correct given `std` and `n` as computed. No issue with the formula itself.

---

## 4. Pooling 3 Trials per Seed

### 4a. What pooling assumes

Pooling all 3 trial scores from all N seeds as if they were N×3 independent observations of the same distribution is an implicit assumption. The SE formula `std / sqrt(n)` where `n = 3N` treats all 3N data points as i.i.d. draws.

### 4b. Whether that assumption holds

Each seed sets the simulator's random state, so different seeds produce genuinely independent environment instances. The 3 trials within a single seed are, however, **not independent**: they share the same seed, i.e., the same environment layout, randomized obstacle positions, connector placement, etc. Variation within a seed reflects only policy stochasticity (small, given ANT is largely deterministic) and small numeric perturbations, not environment variance.

**Consequence:** Within-seed variance is expected to be substantially smaller than between-seed variance. By pooling, the 3 within-seed scores each count as full independent observations and inflate `n` by a factor of 3 without adding proportional independent information. This **understates the SE** (i.e., the metric is again optimistically biased). The true effective sample size for the ship decision is closer to N (the number of seeds), not 3N.

A statistically correct approach would be to first compute the per-seed mean (averaging the 3 trials), then compute the mean and SE over those N per-seed means. This makes the independence of the N seeds do the statistical work, rather than leveraging the pseudo-independence of the 3 trials.

### 4c. Magnitude

If within-seed variance is, say, 20% of total variance and between-seed variance is 80%, the inflated `n = 3N` understates the SE by roughly `sqrt(3 × 0.8 + 1 × 0.2) / sqrt(3) ≈ 0.83×`, i.e., the reported SE is about 17% too small. The actual magnitude depends on empirical variance decomposition and should be estimated from collected data.

---

## 5. Additional Concerns

### 5a. Skipped seeds excluded silently

`seed_sweep.py:258–260` — if a seed fails (timeout or missing YAML), it is silently dropped from `all_totals`. The summary reports `n` (total rows written) but the ship decision is made over whatever subset completed. A single stuck seed (e.g., Gazebo crash) could reduce `n` from 60 to 57 without warning. The user sees a note in stderr per failure, but the `compute_stats` call does not flag that `n < expected`. This is a minor operational risk for the ship decision.

**Recommendation:** Print a warning in `compute_stats` or `main` if `n < args.seeds * 3` before printing the ship metric.

### 5b. Comparison to `yesterday.mean` is manual

The script prints the ship metric but does not load or compare to yesterday's stored value automatically. The human operator must recall or look up yesterday's mean. This creates a transcription error risk. Consider writing `mean_minus_se` to a persistent file (e.g., `results_baseline.json`) for automated day-over-day comparison.

### 5c. `tier2_penalty` sign convention

`seed_sweep.py:131–132` — `penalty` sums the `insertion force` and `contacts` category scores. These scores may be negative (penalty points) depending on aic_engine scoring convention. The `total` field computed at line 143 is `t1_score + t2_score + t3_score`, using the tier-2 aggregate score (`t2_score`), which should already include the penalty. Adding `tier2_penalty` back to `t2_net` in the print statement (`seed_sweep.py:268–269`) for display purposes is fine as long as `tier2_penalty` values are negative and the net is interpreted correctly. This should be verified against the actual scoring YAML output once data is collected.

---

## 6. Summary of Findings

| # | Issue | Bias Direction | Severity |
|---|---|---|---|
| S1 | Population variance (÷n) instead of sample variance (÷n-1) | SE understated → ship bar easier | Low at n≥60; moderate at small n |
| S2 | Pooling 3 within-seed trials as independent observations | SE understated → ship bar easier | Moderate; recommend per-seed mean aggregation |
| S3 | Skipped seeds not flagged before ship metric printout | n could be unexpectedly small | Low operational risk |
| S4 | `yesterday.mean` comparison is manual | Human transcription error risk | Low |
| S5 | `tier2_penalty` sign convention unverified | Possible double-counting in display | Informational — verify against real YAML |

---

## 7. Recommendations (Priority Order)

1. **[High] Aggregate to per-seed means before computing SE.** Replace the flat pool with a two-step computation: per-seed mean from 3 trials, then mean-SE over the N seed means. This gives a statistically correct SE for the ship decision.

2. **[Medium] Use sample variance (n-1 denominator).** Trivial code change; removes bias especially at small N.

3. **[Low] Warn when n < expected.** Add a check in `main` after `compute_stats`: if `stats['n'] < args.seeds * 3`, print a conspicuous warning before the ship metric line.

4. **[Low] Automate baseline comparison.** Persist `mean_minus_se` and yesterday's mean to a JSON file; load automatically at run time.

**Overall assessment:** The mean computation is correct. The SE is systematically understated due to two compounding factors (population variance denominator and non-independent within-seed pooling). The ship decision rule clears a bar that is slightly easier than intended. For large N (≥20 seeds), the combined bias is probably within ~20% of the true SE — acceptable for day-to-day regression detection but not for publication-quality statistics. The most impactful fix is recommendation 1 (per-seed aggregation).

| Sign-off | Role | Status |
|---|---|---|
| Primary | Oversight Lead | SIGNED 2026-05-10 |
