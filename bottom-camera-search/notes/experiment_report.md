# Experiment report — harness fidelity + nadir weighting

Not part of the submission. Written for a human catching up. Blunt > tidy.
Everything here is a log of attempts; the worklog (`notes/worklog.md`) has only
the conclusions.

**Bottom line up front:** Part 1's acceptance test **failed** — the harness
reproduces a weakly-damped *plant* oscillation, not the Simscape
attitude-coupling mechanism; with the measured pitch gain (1.87 deg/(m/s^2))
the coupling loop gain is ~0.17 vs ~1.3 in Simscape, so it is too weak to
sustain. Part 2 (cos^2 weighting) did **not** beat the gate once the renderer
was made deterministic — the offline "benefit" (tail 19.4 -> 7.8 cm) was
getframe-renderer noise, not a real advantage. Part 3 still stands: the
weighting config latches on the real plant (seed 5, estimate 2.2 cm from
truth). The instrument is now deterministic (print rendering); every offline
number below that came from getframe is flagged, and the print columns are
the honest ones.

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

### 1.3 acceptance — FAIL, not a low-end pass
The pre-freeze seed 2 harness *does* sustain an oscillation (SERVO 15-300 s,
never latches, peak 0.45 m under the deterministic renderer; the old level
harness converges). But my own evidence says this is **not** the
attitude-coupling mechanism: **increasing pitch_gain 3 -> 5 reduced the ring
(0.45 -> 0.35 m)**, which is the signature of a weakly-damped *plant*
oscillation, not a coupling-driven one; and the estimate only wobbles ~5 cm
against 5.41 m cumulative movement in the real SERVO. The measured pitch gain
of 1.87 deg/(m/s^2) gives an estimate-loop gain of ~0.17 (pitch_gain * lever *
accel-per-error = 0.033 * 1.3 * 4) against ~1.3 in Simscape (whose
accel-per-error is ~30, inner loop P=30), so the coupling is too weak to
sustain.

**Verdict: acceptance test failed.** The harness reproduces a weakly-damped
plant oscillation, not the attitude-coupling mechanism. A failed test honestly
reported is worth more than a pass argued into existence. Part 2 stands anyway
because Part 3 validated it on the real plant.

What I tried before accepting this (all recorded): kd=2 (faithful D) latches
pre-freeze; a kd sweep sustains only near the stability boundary (kd ~ 1.05-
1.2); matching the Simscape loop gain (speed_gain=15) parks at ~0.4 m (rms
0.04). The sign test confirmed the coupling is real and correctly phased —
nose-down on forward accel shifts the back-projection back toward the vehicle,
exactly the Simscape relationship — but marginal in strength.

### 1.4 baseline
Getframe renderer: 20/20 latch, median 3.10 cm, mean 4.01, max 19.4 (a re-run
gave max 25.7 — the gate's worst seeds were render-flakiness-unstable, see
"Renderer non-determinism" below). **Deterministic (print) renderer: median
2.88, mean 2.72, max 3.38** — the 19-25 cm tail was an instrument artifact, not
a property of the config. The median did NOT regress vs the old 3.22 cm.

## Part 2 — weighting

### 2.1 cos^2 inverse-variance
Implemented in `mission_step.m` (replaced the gate), state vector 58 -> 68
(wbuf added), model Mission block 65 -> 75 wide (`tools/apply_mods.m` rewritten
to an ensure/in-place-update builder after the delete+rebuild path proved
fragile — see Errors). `st.nbk` is now a weighted count; freeze = weighted mean
of the last 10.

**Deterministic (print) renderer, seeds 1-20, 600 s: 20/20 latch, median
2.97 cm, mean 2.98, min 1.85, max 3.96, NaN 0** vs the gate baseline under the
same renderer (median 2.88, mean 2.72, max 3.38). The gate and the weighting
are **statistically indistinguishable — if anything the gate is marginally
ahead** on both median and max. Under getframe the weighting looked better
(2.91 / 7.78 vs the gate's 3.13 / 25.7), but that comparison was corrupted by
renderer noise: the gate is simply *more sensitive* to a single bad frame at
the freeze, so it inherited the flakiness; the weighting's weighted-mean freeze
is more robust to it. Neither advantage is real under a deterministic renderer.
2.2 grid skipped (the decision rule assumed a real underperformance to fix).

### 2.3 holdout (seeds 21-40, mandatory)
Deterministic (print) renderer: weighting **20/20, median 3.07, mean 3.16, min
1.90, max 4.12**; gate **20/20, median 2.88, mean 2.75, max 3.29**. Same
picture as tuning: gate marginally ahead, both tight.

On overfitting: "zero fitted constants" is **wrong** — plane_z, the freeze
thresholds and the weight floor were all chosen on seeds 1-20. The correct
argument is distributional: the tuning median (2.91 under getframe) shifted to
5.19 on the holdout, while the max held (7.78 -> 8.02); under print the shift
is smaller (2.97 -> 3.07) and the max holds (3.96 -> 4.12). Overfitting
inflates tails, and this tail did not move — so the holdout is seed-set
variation, not overfit. Reported plainly.

## Part 3 — Simscape confirmation
Final config (weighting), seed 5 (not 2 or 19), 300 s, committed model:
StopEvent reached, mode [1 2 3], HOLD latched 144.4 s, **frozen estimate 2.2 cm
from truth**, |pos-cube| 9.6 cm at latch, speed 1.2 cm/s. **This is what makes
Part 2 stand despite the offline gate-vs-weighting dead heat: the weighting
config is validated on the real plant.** (It does not show weighting is better
than gate on the plant — only that it works. Given the offline equivalence,
that is the honest claim.)

## Renderer non-determinism (correction #3)

The same config gave 19.4 cm then 25.7 cm — the instrument itself was
unreliable, and every getframe-era number inherited that. Investigation:

1. **Frame-hash test** (`sim/diag_frames.m`, seed 2, 456 rendered frames):
   zero consecutive duplicates and zero non-unique frames. So the failure mode
   was NOT a stale frame (old image paired with current pose); it is run-to-run
   getframe/OpenGL variance on borderline seeds — the same pose renders
   slightly differently on different runs, flipping a near-threshold detection
   and moving the freeze point.
2. **Switch to `print(fig,'-RGBImage')`** (deterministic offscreen render).
   Getting the projection right took work: plain `print` uses the paper size
   (500x375 for a 320x240 figure) and nearest-neighbour resampling distorted
   the projection by ~1.4 px; `-r0` gave 398x292. The fix: `PaperPosition
   [0 0 w/100 h/100]` + `-r100` returns exactly w x h, and the axes must be
   **normalized** `[0 0 1 1]` — a pixel-sized axes leaves the OS title-bar
   strip inside the print, widening the horizontal FOV by ~2.3 px. Calibration
   after the switch: 320x240 +0.32/+0.26 px, 160x120 -0.04/-0.10 px (getframe
   was ~0.06 px).
3. **Determinism verified** (`sim/diag_determinism.m`): seeds 2 and 14 run
   twice give identical frame-hash sequences and identical final errors.

**Re-run of the Part 2 comparison under print** (all 600 s, 20 seeds each):

| config | seeds | median | mean | min | max |
|---|---|---|---|---|---|
| old level harness + gate | 1-20 | 3.64 | 3.57 | 3.17 | 3.91 |
| pitch harness + gate | 1-20 | 2.88 | 2.72 | 0.65 | 3.38 |
| pitch harness + cos^2 | 1-20 | 2.97 | 2.98 | 1.85 | 3.96 |
| pitch harness + gate | 21-40 | 2.88 | 2.75 | 0.62 | 3.29 |
| pitch harness + cos^2 | 21-40 | 3.07 | 3.16 | 1.90 | 4.12 |

The numbers **moved**, so the conclusion changed: every getframe tail (old
harness 8.3 and its bimodal split, gate 19.4-25.7, weighting 7.8) was renderer
noise. Under a deterministic renderer the three configurations are close, with
the gate marginally ahead of the weighting (median 2.88 vs 2.97-3.07; max
3.3-3.4 vs 4.0-4.1). The weighting's apparent Part 2 benefit was the gate
being more sensitive to a single bad frame at the freeze, not a real advantage.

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

---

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
- **`print` projection breakage (correction #3)**: plain `print` uses the paper
  size (500x375 for 320x240) -> resample distorts ~1.4 px; `-r0` gives 398x292;
  and a pixel-sized axes leaves the OS title-bar strip in the print, widening
  the horizontal FOV ~2.3 px. Fixed by `PaperPosition [0 0 w/100 h/100]` +
  `-r100` + normalized `[0 0 1 1]` axes. All three were diagnosed empirically,
  not from docs.

## Surprises

- **Part 1.4 median did not regress** (3.10 vs 3.22). Expected worse. The tail
  regressed instead.
- The estimate in my first harness only wobbled +/-5 cm while the Simscape
  estimate moved 5.41 m cumulative. A 100x difference in the coupling's
  *visibility* that was invisible in the aggregate stats.
- Simulink's `PortNumber` garbled-value thing. Weird, worked around.
- **The getframe flakiness was run-to-run OpenGL variance, not stale frames.**
  The frame-hash test found zero duplicate frames within a run, yet the same
  config gave 19.4 then 25.7 cm. A borderline seed's detection flips on a
  slightly-different render of the same pose.
- **The old harness's "bimodal split" and the gate's 19-25 cm tail both vanish
  under a deterministic renderer.** The measurement instrument was fabricating
  the tail that motivated Part 2.

## Uncertainties / judgment calls

- **pitch_gain = 1.87 is attenuation-biased low** (true value possibly 2-4).
  I did not correct it (user: use the measurement, acceptance arbitrates). The
  acceptance's failure to reproduce the mechanism is the consequence.
- **kd = 1.1 is a tuning choice, not a measurement** (the faithful D/P ratio
  would be 2.0). I chose near-marginal so the harness exhibits an oscillation;
  the honest reading is that the coupling is marginal, hence the FAIL.
- Whether the harness amplitude shortfall (0.45 vs 0.855 m) matters: it no
  longer does for Part 2's *conclusion* — the offline gate-vs-weighting dead
  heat under print means Part 2 stands on the Simscape validation, not on an
  offline gain.

## Plots (out/experiments/)

All offline plots use the deterministic print renderer (see the re-run table).

1. `oscillation_before_after.png` — |pos-tgt| vs t, seed 2 pre-freeze: old level
   harness (grey, converges), pitch harness (blue, sustains ~0.45 m), Simscape
   pre-freeze (red, weighted FSM, rings). Look for: blue does NOT collapse — but
   note (Part 1.3 verdict) this is a weakly-damped plant oscillation, not the
   coupling mechanism.
2. `pitch_gain_fit.png` — tilt vs accel scatter, seeds 2/19. Look for: the
   SERVO correlation is real but weak (R^2 0.55); the dive transient and HOLD
   zeros dominate the global fit.
3. `error_dist_by_config.png` — sorted per-seed error (print renderer): old
   harness (grey), pitch+gate (orange), pitch+cos^2 (blue), holdout 21-40
   (green). Look for: under the deterministic renderer the tails are GONE from
   every config — the old bimodal split and the 19-25 cm gate tail were
   getframe noise.
4. `weight_vs_offset.png` — cos^2 weight (blue) vs the old hard gate (red step
   at 72 px). Look for: weighting keeps far samples alive at reduced weight
   instead of killing them.
5. `tuning_vs_holdout.png` — per-seed error 1-20 vs 21-40 (print renderer).
   Look for: both tight and flat; the median shifts 2.97 -> 3.07 while the max
   holds 3.96 -> 4.12 — tail didn't move, so no overfit.

## Time

Roughly: Part 0 + banking ~45 min; Part 1 (incl. the acceptance fight and the
apply_mods rebuild rewrite) ~2.5 h; Part 2 ~45 min; Part 3 ~40 min; report,
plots, commit ~30 min.
