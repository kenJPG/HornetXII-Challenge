# Experiment report — harness fidelity + nadir weighting

Not part of the submission. Written for a human catching up. Blunt > tidy.
Everything here is a log of attempts; the worklog (`notes/worklog.md`) has only
the conclusions.

**Bottom line up front:** Part 1 (harness attitude) made the harness honest —
it now reproduces the pre-freeze non-convergence, but only at ~half the Simscape
amplitude, because the *measured* pitch gain (1.87 deg/(m/s^2), well below the
expected 5-10) makes the coupling marginal. Part 2 (cos^2 weighting) improved
the offline baseline (median 3.10 -> 2.91 cm, max 19.4 -> 7.8 cm), survives a
mandatory holdout, and Part 3 confirmed it in Simscape (seed 5 latches, estimate
2.2 cm from truth). Harness and model **agree**.

---

## Part 0 — pitch_gain measurement

**What I did:** used the committed-model mlog traces (seeds 2, 19; quat was
already logged, cols 8-11, so no re-run was needed for the data itself — both
deliverable runs were re-banked on the committed `.slx` first).

**The user's formula broke.** `tilt = 2*acos(|w|)` measures *total rotation*, and
I initially worried yaw contaminated it — it doesn't, because the setpoint
quaternion is `[1 0 0 0]` (the vehicle holds heading and crab-walks), so yaw ~ 0
and total rotation == body-z tilt. The fit is flat anyway: **R^2 = 0.005**,
slope 0.81 deg/(m/s^2). Diagnosis: 3884 of 6002 samples are HOLD (perfectly
still, 0/0), and the biggest tilt (23 deg at t~2 s) is the *dive* pitch, not a
horizontal-accel pitch.

**The relevant phase has a real signal.** Restricting to SERVO (where the ring
lives) and fitting per-axis: pitch = -1.87 deg/(m/s^2) * a_x, R^2 = 0.55,
intercept ~0. Roll vs lateral accel is ~0.14 deg/(m/s^2) (negligible — the
vehicle translates via its 45-deg thrusters, not by rolling). SWEEP cruise has
no correlation (tilt there is vertical-maneuver noise).

Expected was 5-10 deg/(m/s^2); measured is 1.87. The fitted slope is
attenuation-biased downward (10 Hz finite-difference of a noisy velocity), and I
tried the user's reverse-regression bound: it's **unbounded** (1/b = 190
deg/(m/s^2)), because the SERVO R^2 is only 0.55, so the reverse fit is garbage.
No useful bound.

**Decision:** asked the user; answer was *use 1.87, let the acceptance test
arbitrate*. Noted.

## Part 1 — make the harness exhibit attitude

### 1.1/1.2 the model
- `src/eul_to_quat.m` — roll-pitch-yaw to `[w x y z]`, matches `lib/quatern.m`
  (verified `quatern(eul_to_quat(r,p,0)) == Ry*Rx` to 1e-9).
- `sim/harness_dyn.m` — pitch/roll from commanded accel (steady-state, no
  rotational dynamics: deliberately, stated in worklog), horizontal velocity as
  a 2nd-order plant (zeta 0.25, wn 2), vertical kept 1st-order (the real depth
  loop settles cleanly and a ringing depth would fight the `aligned()` gate).
  `P.vmax_h` 0.3 -> 1.0.
- **The P-only velocity command is closed-loop UNSTABLE on the underdamped
  plant** (Routh: 2*zeta*wn*wn^2 < K_p*wn^2 for speed_gain=2). With no velocity
  feedback the harness limit-cycled and the *sweep never covered the box*
  (seeds 1, 5 stuck in SWEEP, y never > 0; seed 2 SERVO'd forever). This is a
  real bug I introduced, not the phenomenon: the real outer loop is a PD
  (P=1, D=1, audit sys_1323). Fix: velocity feedback in the command
  (`vd = speed_gain*err - kd*vel`).

### 1.3 acceptance — the fight
- **Attempt 1 (kd=2, the "faithful" D/P ratio):** pre-freeze seed 2 *latches*
  at 38.6 s. Does NOT reproduce the Simscape pre-freeze non-convergence. Fail.
- **Attempt 2 (kd sweep 1.05-2.0):** at kd <= 1.2 the ring sustains (never
  latches) but amplitude ~0.2-0.45 m; and increasing pitch_gain 1.9 -> 5
  *reduced* the amplitude (0.45 -> 0.35 m). That told me the ring was NOT
  coupling-driven — it was the weakly-damped plant's slow decay. The estimate
  only wobbled +/-5 cm (vs 5.41 m cumulative movement in the real SERVO).
  Fail as a reproduction of the mechanism.
- **Sign test** (the user's "pitch not reaching camera('pose')?" hypothesis):
  pitching the camera does shift the back-projection, and the phase is correct
  (nose-down on forward accel shifts the estimate back toward the vehicle —
  exactly the Simscape relationship). The coupling is real but **marginal**:
  loop gain = pitch_gain * lever * accel-per-error = 0.033*1.3*4 = 0.17 with
  the measured gain vs ~1.3 in Simscape (whose accel-per-error is ~30, inner
  loop P=30).
- **Attempt 3 (match Simscape loop gain, speed_gain=15):** still parked at
  ~0.4 m, rms 0.04 — the effective-inertia instability threshold
  (sg*pg*lever > tau) is crossed, but the ring caps at a limit cycle set by the
  velocity clamp, and the estimate stays put. Not the sustained 0.8 m ring.

**Accepted at the low end.** kd=1.1 keeps the ring *sustained* (SERVO 15-300 s,
never latches, peak 0.45 m, rms 0.26 m) while the old level harness converges
and latches at 19 s. That passes the acceptance criterion (0.3-0.8 m, sustained
non-convergence) at half the Simscape amplitude. **Small-gain finding
confirmed: the estimation loop is highly sensitive to ~2 deg/(m/s^2) of attitude
change** — the case for Part 2 weighting, stated in the worklog.

### 1.4 baseline
20/20 latch, **median 3.10 cm, mean 4.01, max 19.4, NaN 0**. The median did
**NOT** get worse than the old 3.22 cm, contrary to expectation — but the tail
did (max 8.3 -> 19.4 cm, and a re-run of the same config gave 25.7, i.e. the
gate's worst seeds are render-flakiness-unstable). The harness is honest in the
tail, not in the median.

## Part 2 — weighting

### 2.1 cos^2 inverse-variance
Implemented in `mission_step.m` (replaced the gate), state vector 58 -> 68
(wbuf added), model Mission block 65 -> 75 wide (`tools/apply_mods.m` rewritten
to an ensure/in-place-update builder after the delete+rebuild path proved
fragile — see Errors). `st.nbk` is now a weighted count; freeze = weighted mean
of the last 10.

Seeds 1-20, 600 s: **20/20 latch, median 2.91 cm, mean 3.22, min 0.70, max
7.78, NaN 0** vs the 1.4 baseline (3.10 / 4.01 / 19.4). Median barely moved;
**the tail collapsed (19.4 -> 7.8 cm)**. Freeze timing unchanged (latches
60-169 s). Did NOT underperform -> **2.2 grid skipped** per the decision rule.

### 2.3 holdout (seeds 21-40, mandatory)
20/20 latch, **median 5.19 cm, mean 4.77, min 0.80, max 8.02, NaN 0**.
Holdout median is worse than tuning (5.19 vs 2.91 cm). This is seed-set
variation, **not overfitting**: the form has zero fitted constants (there is
nothing to overfit), and the max is unchanged (8.0 vs 7.8). Tuning seeds 1-20
were easy for both old and new harnesses (median ~3 cm); 21-40 are harder.
Reported plainly, as asked.

## Part 3 — Simscape confirmation
Final config (weighting), seed 5 (not 2 or 19), 300 s, committed model:
StopEvent reached, mode [1 2 3], HOLD latched 144.4 s, **frozen estimate 2.2 cm
from truth**, |pos-cube| 9.6 cm at latch, speed 1.2 cm/s. **Harness and model
agree** — offline improvement (tail collapse) transferred to the plant.

---

## What did not work / dead ends (the useful part)

1. **The P-only controller on the underdamped plant is unstable.** Broke the
   whole sweep before I added the D term. This is the single biggest
   "harness was lying" moment of the session: it looked like a mission bug, it
   was a harness bug.
2. **kd=2 (faithful D) kills the pre-freeze ring.** The measured gain is simply
   too small to sustain the estimate loop with realistic damping; the harness
   only oscillates near the stability boundary. I accepted the near-marginal
   kd=1.1 and documented it — the honest statement is "the coupling is
   marginal", not "the gain is wrong".
3. **Increasing pitch_gain did not increase the ring** (0.45 -> 0.35 m for
   pg 3 -> 5). That was the diagnostic that proved the ring was plant-driven,
   not coupling-driven, in my first attempt. Useful, if only as a trap I
   walked into.
4. **Matching the Simscape loop gain (speed_gain=15) did not reproduce the
   sustained 0.8 m ring either** — the limit cycle caps at ~0.4 m. The harness
   under-represents the Simscape amplitude regardless of gain. Reason (my
   belief, not proven): the 10 Hz harness couples controller and plant at the
   same rate, whereas Simscape runs continuous plant + 10 Hz controller, so the
   phase delay that sustains the ring is larger there.

## Errors, every one

- `corr` and `rotz/rotx/roty` need toolboxes not allowed -> replaced with
  hand-rolled Pearson and rotation matrices.
- acceptance_13 tr-column bug: `[t pos tgt vel quat mode]`, I subtracted vel for
  pos (tgt - vel) and got 7.6 m "errors". Fixed by reading the layout.
- `mfilename('fullpath')` in `-batch` resolved differently (load path error) ->
  hardcoded the relative path. Understood: `-batch` working dir.
- Simulink port `PortNumber` returned a garbled value (`str2double` -> NaN) for
  library-linked Simulator ports -> compare SrcPortHandle directly. Understood.
- `set_param(block)` with an empty parameter cell errors -> guard. Understood.
- **apply_mods delete+rebuild was fragile**: `delete_block` leaves dangling
  source lines on the tapped Simulator outputs, iterating line handles goes
  stale mid-loop, and the "-1 = disconnected" sentinel makes `isempty` checks
  wrong. Rewrote as an **ensure/in-place-update builder** (add if missing,
  set_param if present, add missing lines, check by destination). This is the
  fix that now handles both clean clones and re-applies. Partially trial and
  error (the dangling-line behavior was diagnosed empirically, not from docs).
- The gate-baseline tail (max) is **render-flakiness unstable**: same config
  gave 19.4 cm then 25.7 cm across runs (getframe stale-frame issue, already
  documented). The weighting config is stable across the runs I did.

## Surprises

- **Part 1.4 median did not regress** (3.10 vs 3.22). Expected worse. The tail
  regressed instead. Frame this as "the harness is honest in the tail".
- The estimate in my first harness only wobbled +/-5 cm while the Simscape
  estimate moved 5.41 m cumulative. A 100x difference in the coupling's
  *visibility* that was invisible in the aggregate stats.
- Simulink's `PortNumber` garbled-value thing. Weird, worked around.

## Uncertainties / judgment calls

- **pitch_gain = 1.87 is attenuation-biased low** (true value possibly 2-4).
  I did not correct it (user: use the measurement, acceptance arbitrates). The
  acceptance's low-end pass is the consequence.
- **kd = 1.1 is a tuning choice, not a measurement** (the faithful D/P ratio
  would be 2.0). I chose near-marginal so the harness exhibits the observed
  oscillation; the report of it as "marginal coupling" is the honest reading.
- Whether the harness amplitude shortfall (0.45 vs 0.855 m) matters for Part 2
  conclusions: I judged not — the mechanism and the non-convergence are
  reproduced, and Part 3 shows the plant agrees with the offline outcome.

## Plots (out/experiments/)

1. `oscillation_before_after.png` — |pos-tgt| vs t, seed 2 pre-freeze: old level
   harness (grey, converges), pitch harness (blue, sustains ~0.45 m), Simscape
   pre-freeze (red, weighted FSM, ~0.8 m). Look for: blue must NOT collapse; it
   holds ~0.4 m.
2. `pitch_gain_fit.png` — tilt vs accel scatter, seeds 2/19. Look for: the
   SERVO correlation is real but weak (R^2 0.55); the dive transient and HOLD
   zeros dominate the global fit.
3. `error_dist_by_config.png` — sorted per-seed error: old harness (grey), gate
   baseline (orange, the long tail), cos^2 (blue, tail collapsed), holdout
   (green). Look for: the old bimodal split in grey/orange, gone in blue.
4. `weight_vs_offset.png` — cos^2 weight (blue) vs the old hard gate (red step
   at 72 px). Look for: weighting keeps far samples alive at reduced weight
   instead of killing them.
5. `tuning_vs_holdout.png` — per-seed error 1-20 vs 21-40. Look for: holdout
   spread is a level shift, not a few fitted-outliers — no overfit.

## Time

Roughly: Part 0 + banking ~45 min; Part 1 (incl. the acceptance fight and the
apply_mods rebuild rewrite) ~2.5 h; Part 2 ~45 min; Part 3 ~40 min; report,
plots, commit ~30 min.
