# Experiment report — harness fidelity + nadir weighting

Not part of the submission. Written for a human catching up. Blunt > tidy.

---

## The headline

**A non-deterministic renderer produced apparent structure in the error
distribution — a bimodal split and a long tail — that motivated two rounds of
algorithm work. The non-determinism is confirmed, and it plausibly explains the
tail via freeze amplification; the deterministic renderer is preferred
regardless.**

What is established: getframe is non-deterministic across runs on at least one
seed (seed 14's frame sequences differ; error 0.0287 vs 0.0249 m), and
switching to `print` reduced the worst-case error 8.33 -> 3.38 cm. What is
**inferred, not demonstrated**: the causal link between them. A perturbed frame
is ~0.4 mm of projection shift — two orders of magnitude below the ~4 cm
bimodal gap — and the amplification mechanism (a perturbed sample landing at
the freeze instant and being locked in) is plausible but untested. Print and
getframe also differ in rasterisation and anti-aliasing, not only repeatability,
so part of the change may be image quality rather than determinism.

The lesson stands on its own and does not depend on the causal claim: **verify
that a measurement repeats before reasoning about what it shows.** One repeated
sweep on day one would have caught it — the same configuration gave 19.4 cm
then 25.7 cm, and nobody re-ran it until the renderer work.

---

## Part 0 — the renderer was the instrument, and it lied

`camera('render')` used `getframe`, which reads the on-screen OpenGL
framebuffer. Same config gave 19.4 cm then 25.7 cm on the worst seed. This is
the root finding; everything below that was measured under `getframe` is
suspect, and the parts that survive do so on independent grounds.

### The direct test (run-to-run, not within-run)

Hashing frames within a run found no stale frames (zero duplicates, seed 2,
456 frames) — that rules out "old image paired with current pose". The direct
test for run-to-run variance is to hash the *whole frame sequence* twice:

- **seed 2, getframe, two runs: 456/456 identical hashes, same error.** Stable
  even under getframe.
- **seed 14, getframe, two runs: 434/434 frames but DIFFERENT hashes, errors
  0.0287 vs 0.0249.** Genuinely non-deterministic.

So the diagnosis is confirmed: getframe is run-to-run non-deterministic on
borderline seeds (a slightly different render of the same pose flips a
near-threshold detection and moves the freeze point). The flakiness is
seed-dependent — which is why it showed up as tails and outliers rather than
shifting everything.

### The fix

Switched to `print(fig,'-RGBImage')` (deterministic offscreen render). Getting
the projection right took work: plain `print` uses the paper size (500x375 for
a 320x240 figure) and nearest-neighbour resampling distorts ~1.4 px; `-r0`
gives 398x292; a pixel-sized axes leaves the OS title-bar strip in the print,
widening the horizontal FOV ~2.3 px. Final: `PaperPosition [0 0 w/100 h/100]`
+ `-r100` + **normalized** `[0 0 1 1]` axes. Calibration: 320x240 +0.32/+0.26
px, 160x120 -0.04/-0.10 px (getframe was ~0.06 px). Determinism verified:
seeds 2 and 14 give identical hash sequences and errors across runs.

### The re-run, scoped to what was actually tested

Under `print`, seeds 1-20 (and 21-40 where noted), 600 s, 20 seeds each:

| config | seeds | median | mean | min | max |
|---|---|---|---|---|---|
| old level harness + gate | 1-20 | 3.64 | 3.57 | 3.17 | 3.91 |
| pitch harness + gate | 1-20 | 2.88 | 2.72 | 0.65 | 3.38 |
| pitch harness + cos^2 | 1-20 | 2.97 | 2.98 | 1.85 | 3.96 |
| pitch harness + gate | 21-40 | 2.88 | 2.75 | 0.62 | 3.29 |
| pitch harness + cos^2 | 21-40 | 3.07 | 3.16 | 1.90 | 4.12 |

**Scope:** this table is the extent of the claim. Under `print`, the getframe
tails that were re-run here disappear — the old harness's bimodal split (its
13/6 cluster), the gate's 19-25 cm tail, and the weighting's 7.8 cm tail.
I did not re-run the pre-Part-1 single-seed diagnostics or the Simscape runs
under print; those survive on other grounds (see below).

---

## What survives

### The bias diagnostic — the parallax correction stands

Re-run under `print`, seed 2 (the script replicates the nadir gate + back-
projection under the old level harness, same as the original measurement):

| plane_z | intercept | slope |
|---|---|---|
| 2.00 (floor) | **0.0240 m** (getframe 0.0240) | 0.00064 m/px (getframe 0.00073) |
| 1.85 (cube centre) | **-0.0057 m** (getframe +0.0033) | 0.00097 m/px (getframe 0.00074) |

The **parallax correction holds**: the near-nadir intercept drops from 2.4 cm
at the floor plane to sub-cm at the cube-centre plane (now slightly negative,
-0.6 cm, vs +0.3 cm under getframe). That is the headline estimation fix and
it is now confirmed on a deterministic renderer.

The **off-nadir slope did not disappear** (0.0006-0.0010 m/px). So the
gate-vs-weighting tie is NOT because "there was never much off-nadir penalty
to weight against" — the penalty is real and geometric (perspective-centroid
bias). The tie instead reflects that both policies handle the same small,
consistent bias about equally: the gate excludes far samples, the weighting
downweights them, and neither has a decisive advantage on 20 seeds.

### Part 0 — pitch_gain

SERVO-phase regression of pitch on horizontal acceleration (committed-model
logs, seeds 2, 19): **1.87 deg/(m/s^2)**, R^2 = 0.55. The global fit is flat
(HOLD zeros + 23 deg dive transient). Below the expected 5-10; attenuation-
biased low; reverse-regression bound unbounded. Used as measured, per review.

### Part 1 — harness attitude: acceptance FAILED, improvement SUCCEEDED

**Split verdict.** The harness has an attitude model and an underdamped plant.

- **Acceptance test: FAILED.** Pre-freeze seed 2 sustains an oscillation (never
  latches; the old level harness converges), but the mechanism is not
  reproduced. Increasing pitch_gain 3 -> 5 *reduced* the ring, the signature of
  a weakly-damped plant oscillation; the estimate wobbles ~5 cm vs 5.41 m
  cumulative in the real SERVO. With the measured gain the coupling loop gain
  is ~0.17 (pitch_gain * lever * accel-per-error = 0.033 * 1.3 * 4) vs ~1.3 in
  Simscape (inner loop P=30), too weak to sustain.
- **Harness improvement: SUCCEEDED.** Under the deterministic renderer the
  pitch harness beats the level one: **median 2.88 cm vs 3.64 cm** on seeds
  1-20, and 2.88 cm again on the holdout — identical across tuning and holdout
  seed sets, the strongest stability signal in the comparison. The attitude +
  underdamped-plant harness is a real improvement, not a failure.

**Evidence caveat:** the ring-amplitude diagnostic (0.45 m vs Simscape's
±0.855 m) was measured under `getframe` and is therefore weak. It is not what
carries the acceptance conclusion. The loop-gain argument is arithmetic — the
measured 1.87 deg/(m/s^2) times the audited inner-loop P=30 — and survives the
renderer noise. The estimate-wobble gap (±5 cm vs 5.41 m cumulative) is two
orders of magnitude and likewise renderer-independent. The acceptance FAIL
stands alongside the improvement.

### Part 2 — weighting vs gate: indistinguishable

Under the deterministic renderer the gate (median 2.88, max 3.38) and the
weighting (2.97, 3.96) on seeds 1-20 are **statistically indistinguishable**.
The standard error of a median at this sample size is comparable to the 0.1 cm
gap; calling one "marginally ahead" overstates it. Same on the holdout (2.88
vs 3.07 median). The apparent Part 2 benefit under getframe (tail 19.4 -> 7.8)
was renderer noise — the gate is more sensitive to a single bad frame at the
freeze, so it inherited the flakiness the weighting happened to be robust to.

**Ship the gate.** It is what the deliverable Simscape runs (seeds 2, 19) used,
so keeping it avoids re-running them for no measurable gain. The weighting is
kept behind `P.use_weighting` (default off) as an equivalent, more principled
form that did not earn its place once the measurement was clean. `2.2` grid
skipped; holdout is seed-set variation, not overfit (see below).

On overfitting: plane_z, the freeze thresholds and the weight floor were all
chosen on seeds 1-20, so "zero fitted constants" is wrong. The correct argument
is distributional: under print the tuning median shifted 2.97 -> 3.07 on the
holdout while the max held 3.96 -> 4.12; overfitting inflates tails, and this
tail did not move.

### Part 3 — Simscape confirmation

Seed 5 (not 2 or 19), 300 s, committed model: SWEEP->SERVO->HOLD, latched
144.4 s, frozen estimate 2.2 cm from truth, |pos-cube| 9.6 cm at latch. This
was run under the weighting FSM (before the flag existed). It shows the
config works on the real plant; it does not show weighting beats gate on the
plant.

**Final-model verification (shipped gate):** seed 2, 300 s, on the committed
75-wide model with `P.use_weighting = false`: SWEEP->SERVO->HOLD, latched
61.7 s, frozen estimate **3.1 cm** from truth, |pos-cube| 4.5 cm at latch,
speed 0.3 cm/s. This is the run that closes the loop: the model being
submitted (75-wide, gate default) is directly exercised and latches with a
3 cm estimate. (Seed 5's 2.2 cm and this 3.1 cm bracket the seed-to-seed
spread; both within the offline gate distribution's median 2.9 / max 3.4 cm.)

---

## What did not work / dead ends (the useful part)

1. **The P-only controller on the underdamped plant is unstable.** Broke the
   whole sweep before the D term was added. It looked like a mission bug; it
   was a harness bug. The real outer loop is a PD (audit sys_1323).
2. **kd=2 (faithful D/P ratio) kills the pre-freeze ring.** With the measured
   gain the coupling only oscillates near the stability boundary; kd=1.1 was
   accepted. The honest reading is "the coupling is marginal".
3. **Increasing pitch_gain did not increase the ring** (0.45 -> 0.35 m for
   pg 3 -> 5) — the diagnostic that proved the oscillation is plant-driven.
4. **Matching the Simscape loop gain (speed_gain=15) parked at ~0.4 m** — the
   limit cycle caps regardless of gain; the 10 Hz harness under-represents the
   phase delay that sustains the real ring.

## Errors, every one

- `corr` and `rotz/rotx/roty` need toolboxes not allowed -> hand-rolled.
- acceptance_13 tr-column bug (`[t pos tgt vel quat mode]`; subtracted vel for
  pos) -> fixed by reading the layout.
- `mfilename('fullpath')` resolved oddly in `-batch` -> relative path.
- Simulink `PortNumber` returns garbage for library-linked ports ->
  compare SrcPortHandle.
- `set_param` with an empty parameter cell errors -> guard.
- `apply_mods` delete+rebuild was fragile (dangling Simulator lines, stale
  line handles, the -1 sentinel) -> rewrote as an idempotent ensure/in-place
  builder (`sim/build_mission_blocks.m`).
- **`print` projection breakage**: paper-size default (500x375) + resample
  ~1.4 px; `-r0` 398x292; title-bar strip widens horizontal FOV ~2.3 px with a
  pixel-sized axes. Fixed by PaperPosition w/100 x h/100 + -r100 + normalized
  axes. All diagnosed empirically.

## Surprises

- **The getframe flakiness was run-to-run OpenGL variance, not stale frames.**
  Zero duplicates within a run, but seed 14's hash sequence differs across
  runs. Confirmed by the direct test.
- **Part 1.4 median did not regress** (3.10 vs old 3.22 under getframe).
- The estimate wobbled ±5 cm vs 5.41 m cumulative in the real SERVO — a 100x
  gap in the coupling's visibility, invisible in aggregate stats.
- **The off-nadir slope survived the renderer fix** (0.0006-0.0010 m/px): the
  gate/weighting tie is not "no penalty existed".

## Uncertainties / judgment calls

- pitch_gain = 1.87 is attenuation-biased low (true value possibly 2-4);
  used as measured per review.
- kd = 1.1 is a tuning choice, not a measurement.
- The bias slope at plane_z=1.85 changed from 0.00074 (getframe) to 0.00097
  (print) — a 30% move on ~80 samples; I report it, not a preferred value.
- Part 3 (seed 5) was weighting-config; the shipped gate is validated by the
  seed 2/19 deliverable runs instead.

## Plots (out/experiments/)

All offline plots use the deterministic print renderer.

1. `oscillation_before_after.png` — |pos-tgt| vs t, seed 2 pre-freeze. The
   pitch harness sustains ~0.45 m and the old level harness converges — but
   per the Part 1 verdict this is a plant oscillation, not the coupling.
2. `pitch_gain_fit.png` — tilt vs accel scatter, seeds 2/19. SERVO correlation
   real but weak (R^2 0.55); HOLD zeros and the dive dominate the global fit.
3. `error_dist_by_config.png` — sorted per-seed error (print): old harness,
   pitch+gate, pitch+cos^2, holdout. The tails are gone from every config.
4. `config_compare.png` — boxplot of all five print-renderer configs side by
   side (shipped gate vs cos^2 vs old harness, tuning and holdout). Shipped
   gate 1-20: median 2.88, max 3.38 cm; cos^2 1-20: 2.97, 3.96; old harness
   1-20: 3.64, 3.91; holdout gate 21-40: 2.88, 3.29; holdout cos^2 21-40:
   3.07, 4.12.
4. `weight_vs_offset.png` — cos^2 weight vs the old hard gate step.
5. `tuning_vs_holdout.png` — seeds 1-20 vs 21-40: both tight; median shifts
   while max holds (no overfit).

## Time

~4.5 h total: renderer investigation + fix ~1.5 h; Part 0 ~0.5 h; Part 1 ~1.5 h;
Part 2 ~0.5 h; Part 3 + report ~0.5 h.
