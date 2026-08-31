# HornetXII bottom-camera-search — worklog

Session 1 (Hermes, interrupted; continued in opencode).

## Status at handoff

- Setup done: repo at `C:\Users\kenne\HornetXII-Challenge`, branch `challenge/bottom-camera`,
  `src/ sim/ notes/` created, root `.gitignore` extended (slprj/, *.slxc, *.autosave, *.asv, out/).
- MATLAB R2026a verified working from WSL (`matlab.exe` interop):
  `2026a`, `VehicleParameters` runs, `Environment.target.xy = [4 -3]`,
  `Environment.target.pos = [4 -3 1.85]` (cube centre; floor at z=2, side 0.3).
  NOTE: `-batch` does NOT load the project, so `lib/` must be added by hand:
  `matlab -batch "addpath('lib'); VehicleParameters; ..."`.
- Step 1 model audit: complete (see below). Source of truth: unpacked `.slx` XML
  (`unzip HornetXII_Challenge.slx`, read `simulink/systems/*.xml`; library-linked
  blocks carry params in `<InstanceData>`).

## Step 1 audit — verdicts

Conventions verified against `lib/quatern.m`: quaternion `[w x y z]`, `Rq = NED<-BODY`,
z down (floor at +2, deeper = larger z), `quatern` errors on `|norm(q)-1| > 1e-6`.

| Lead | Verdict | Evidence |
|---|---|---|
| `Vehicle.Addedmass = zeros(6,6)` | CONFIRMED | VehicleParameters.m L34. No added-mass inertia anywhere; plant is more responsive than real water. |
| `Vehicle.lineardampingcoe = [0 0 0 0 0 0]` | CONFIRMED | L37. Linear damping matrix in Hydrodynamics (`sys_1213`) builds diag from this → all zero. Only quadratic damping (L41) remains; vanishes near hover. |
| `Vehicle.CoB = [0 0 0.05]` destabilising | **REFUTED** | Hydrostatics (`sys_1175`): `BODY-CoB` Rigid Transform has `TranslationCartesianOffset = -Vehicle.CoB`, so the buoyancy frame sits at z=-0.05 = 5 cm ABOVE CoG (z-down). The minus sign repairs the author's z-convention slip; effective CoB above CG is the restoring (stable) configuration the comment claims. Buoyancy block = `sm_lib External Force and Torque` at that frame. |
| ~5.8 N net buoyancy vs feedforward | CONFIRMED (numbers); feedforward includes it | Buoyancy 1000·9.78017·0.0179 = 175.07 N; weight 17.30393·9.78017 = 169.23 N; net +5.83 N up. `sys_1245` compensation constants include BOTH `Vehicle.buoyancyforcevec` and `Vehicle.gravityforcevec`; Sum4 `Inputs=-+|` (force) and Sum3 `|+-` (moment) — feedforward applies the net of both, so trim is compensated, not the 5.8 N. |
| Outer-loop PD with non-zero I, LimitOutput=off | PARTIAL — I-gain CONFIRMED, LimitOutput REFUTED | `sys_1323` (Position&Orientation→Velocity): only `PID Controller1` active — `Controller=PD, P=1, I=1, D=1` (I silently ignored), **LimitOutput=ON** ±5, Ts=0.1. Six more PIDs (Controller9–14) are COMMENTED OUT. |
| Inner-loop untouched defaults P=1,I=1,D=1 | REFUTED as stated | `sys_1332` (Velocity→Acceleration): 3× PD `P=30, D=6` with **LimitOutput=OFF but ±0.5 limits populated** (limits do nothing — this is where the "limits ignored" lead is true); 3× PID `P=20, I≈0 (0/0.001/0.01), D=5–50`, LimOut=off. The P=1,I=1,D=1 blocks are the outer loop's commented-out spares, not inner loop. |
| Tiles 61–70 missing = hole in floor? | **REFUTED — naming artefact** | Solved the tile wiring graph (100 lines in `sys_60`; each tile edge frame = ±side/2 via StandardAxis transforms; Xleft=X-1, Ytop=Y+1, Xright=X+1, Ybot=Y-1): all 100 tiles land on a complete 10×10 grid, floor 20×20 m, zero inconsistencies, no empty cells. Names run Tile1–60 + Tile71–110 (row 7 numbering skipped); wiring order is scrambled but the physical floor is solid. Seafloor frame at NED `[-10 0 2]` (from `sys_1413` NED-Seafloor transform) → floor spans NED x,y ∈ ±10. |
| (extra) Cube | — | `sm_lib Brick Solid`, `BrickDimensions = Environment.target.side*[1 1 1]` (0.3³), Mass=1, placed by `Place on seafloor` at `Environment.target.pos(:).'`. |
| (extra) Trajectory Planning | — | Subsystem is COMMENTED OFF at top level (Constant1 drives the setpoint directly; Constant is also commented). Annotation in root: "It's weird that the running the left one will result in a sigularity failure but the right one won't". |
| (extra) Vehicle frames | — | Thruster config: 4 vertical (down) + 4 at 45°; allocation via pinv of [ori; r×f] (L92). CoG at body origin. |

**No controller parameters were changed** — retuning is out of scope by design (documented
decision: half-retuned is harder to defend than documented).

---

## Session 2 — build, offline sweep, bias diagnosis, Simscape integration

### Steps 2–6 delivered

- `src/camera.m` — intrinsics/pose/render. Pose assertion passed (`R_nc*[0;0;1] == [0;0;1]`).
  Two renderer findings that mattered:
  - MATLAB's camera basis is horizontally mirrored vs the NED convention; fixed with a
    `fliplr` at the end of `render` (verified empirically during calibration).
  - The **first getframe after figure creation is stale** (OpenGL init). Added a one-time
    warm-up frame; without it the first estimate in every session was wrong.
  - `camva` calibration: MATLAB's camva is the vertical view angle; with a 320×240
    viewport the focal length a point sees is `fx = (H/2)/tan(camva/2)`. Setting
    `camva = 2*atan((H/2)/fx_design)` reproduces the design `fx=160` exactly (marker at
    0.6 m off boresight, 1.45 m range landed at du = 66.15 px vs predicted 66.21).
- `src/detect_red_blob.m`, `src/backproject_to_floor.m`, `src/mission_step.m`,
  `sim/offline_sim.m` — as briefed. The ratio-mask detector never needed the
  connected-component upgrade: no two-blob failure was ever observed.
- Offline gate (pre-freeze): 20/20 latched, errors 1.2–1.7 cm.

### Failure 1: Simscape converges but won't settle (attitude-coupled estimate)

The Simscape vehicle rings around the cube (±0.8 m) and never latches HOLD, while the
offline harness (no attitude) latches every time. Instrumented diagnosis on seed 2:

| metric | value | threshold |
|---|---|---|
| min speed in SERVO | 0.000 m/s | 0.05 |
| target-estimate movement in SERVO | 5.41 m total | — |
| max tilt in SERVO | 3.7° | — |
| err behaviour | rings at ~0.81 m amplitude | — |

Back-projection depends on attitude; at 1.2 m altitude a few degrees of deceleration
pitch shifts the floor intersection by ~10 cm, a moving estimate re-commands
acceleration, and the zeroed linear damping (audit, L37) lets the ring grow. The
point-mass harness could not exhibit this.

**Fix: freeze the target estimate.** On entering SERVO, once there are ≥10 good
(near-nadir) back-projections AND the vehicle is within 0.2 m, lock `st.tgt` to the
**mean of the last 10 back-projections** (a rolling 3×10 buffer in the FSM state) rather
than the instantaneous EMA value. HOLD then latches (seed 2 at t=30.4 s, |pos−tgt|
= 3.4 cm, speed 1.3 cm/s).

Risk note: I identified before running the regression sweep that freezing early would
discard the EMA's averaging and might regress offline accuracy, and proceeded anyway.
It did regress (median 2 cm → 6.9 cm). Flagging a risk and not acting on it was the
failure mode for that cycle; the diagnosis below recovered it.

### Failure 2: freeze regressed offline accuracy (bias diagnosis)

Bias-vs-off-nadir scatter on seed 2 (every accepted back-projection, error vs true cube):

| plane_z | slope (m/px) | intercept (m) |
|---|---|---|
| 2.00 (floor) | 0.00073 | 0.0240 |
| **1.85 = 2.0 − cube_side/2** | **0.00074** | **0.0033** |
| 1.70 (top face) | 0.00116 | −0.0020 |

Intercept 2.4 cm at the floor plane and 0.3 cm at the cube-centre plane confirms the
Step 4 prediction (the centroid sits half a cube-side above the floor; intersecting the
floor overestimates offset). **Fix: `P.plane_z = 2.0 − cube_side/2 = 1.85`.**

A residual slope ~0.0007 m/px survives and is plane_z-independent. See "Remaining
limitation" below.

### Nadir gate

A nadir gate (only fold in back-projections whose blob is within a radius of the
principal point) cut the parallax-fed estimate wander. Tuning:
- **0.30 × width → 4 latch failures** (16/20): the estimate starved — too few accepted
  samples, and SERVO never built a stable estimate.
- **0.45 × width → 20/20**, median 3.2 cm. This is the committed value.

### Sweep statistics — final configuration

`out/sweep_offline.csv`, 20 seeds, 600 s horizon, point-mass harness:

- latch: **20/20**; median **3.22 cm**; mean 4.5 cm; min 1.4 cm; max 8.33 cm; NaN 0.
- **Bimodal**: 13 seeds 1.4–4.1 cm, 6 seeds 6.9–8.3 cm (one at 6.9). The cluster a seed
  lands in is set by the freeze point: freezing while still off-nadir bakes in up to
  ~9 cm (residual slope × ~123 px). Not fixed; the clean fix would be a nadir-weighted
  mean at freeze rather than the last 10 samples. **This is the primary remaining
  limitation.**
- The 20-seed statistics used **160×120 renders + geometric fast-reject** (project the
  cube centre before rendering; skip frames outside the image + 0.2×width margin). The
  detector/back-projection are angular, so fx scales with resolution and results are
  equivalent. This is geometric rejection of negatives: the harness reads the target
  position to cull the scene, the detector/mission never do. Wall time: ~46 s for the
  whole sweep vs ~10 min at 320×240.
- **Deliverable Simscape runs render at 320×240 with fast_reject off.**

### Second harness/model divergence (recorded per reviewer)

The Simscape vehicle cruises at **~1 m/s** vs the harness's **0.3 m/s** clamp (first
divergence was the attitude coupling). Consequences: offline timing figures do not
transfer — only pass/fail does. Do not quote offline `t_latch` as a prediction for
Simscape.

### Simulink integration (Step 7)

Two blocks, wired programmatically in a scratch copy (identical to the manual edits;
the `.slx` on disk is untouched):
- **Camera** — Interpreted MATLAB Fcn, `sim_camera_step(u(1:3), u(4:7))`, output 4,
  **sample time 0.1 (never −1)**. Input is `mux([eta→Bus to Vector→Demux→xyz], eta Q)`.
  Note: the model's `eta` is a **6-element bus** (`[x y z φ θ ψ]`), not the 3-vector the
  brief assumed; `eta Q` is a plain 4-vector quaternion. The image never becomes a
  Simulink signal.
- **Mission** — Interpreted MATLAB Fcn `mission_slx(u)`, output 65
  (`[setpoint 7; state 58]`), state fed back through a **Unit Delay** (initial zeros)
  so the FSM is visible and loggable. 7-vector replaces Constant1 (left in place,
  disconnected). FSM state is a 58-vector `[mode wp settle freeze nbk tgt(3) buf(30)
  hist(20)]`; NaN target/buffer slots are sentineled (−9999) because the Interpreted
  MATLAB Fcn block rejects NaN outputs (found empirically — the block dies silently
  otherwise).

Logging during Simscape runs uses `mlog` (in-process persistent channels dumped after
`sim` returns) — immune to the R2026a To-Workspace change (probe confirmed To-Workspace
now lands in `out.<VariableName>`, not the base workspace).

### Model modification is now in the repo (not a hand edit)

The two-block wiring has been applied to the real `HornetXII_Challenge.slx` via
`tools/apply_mods.m` (idempotent — a no-op if the blocks are already present; `true` to
force re-apply), and the modified model is committed. The earlier statement that "the
human makes these two edits by hand" was a **prompt-level instruction, not from the client
brief** — the brief says nothing about how the model is modified. That mis-attribution
(flagging a setup-prompt instruction as a brief requirement) is a reasoning error to watch
for; it is recorded here per review.

Verification after save (reopened model):
- `Camera.SampleTime = 0.1` (never −1), `OutputDimensions = 4`, fcn `sim_camera_step(u(1:3), u(4:7))`.
- `Mission.SampleTime = 0.1`, `OutputDimensions = 65`, fcn `mission_slx(u)`; Mux input 5.
- `Constant1` outport handle is −1 (disconnected); `Controller in:1` is fed by `MisDemux`
  (the mission setpoint), `in:2–5` unchanged from `Simulator`.
- Port mapping confirmed by logging the Mission `pos` input over a 20 s sim: it starts at
  the model's true initial state `[0 0 0]` (not the harness's `[0;0;0.5]`) and moves
  smoothly as position along the sweep track (e.g. to `[3.85, −6.0, 0.46]` on the first
  track), not quaternion-like. Note the vehicle's initial state is `[0 0 0]`; the
  `[0;0;0.5]` start is specific to the point-mass harness.
- A 20 s sim of the saved model compiles and runs (StopEvent reached, mlog populated).
- **Committed-model end-to-end check** (`sim/check_committed.m`, seed 2, 300 s, run
  directly against the saved `.slx`): StopEvent reached, mode trace [1 2 3], first
  detection 15.2 s, HOLD latched 71.9 s, estimate 2.3 cm from truth, |pos−cube| 8.6 cm,
  speed 1.0 cm/s — bit-for-bit the same as the earlier scratch-built run. The committed
  model and the validation wiring are equivalent.

`notes/model_edits.md` remains as the manual description; `tools/apply_mods.m` is the
machine-applied source of truth and can rebuild a clean clone.

## Harness fidelity + nadir weighting (second review round)

The blow-by-blow lives in `notes/experiment_report.md`; this is the
conclusions version.

### Measured pitch gain
From the committed-model logs (seeds 2, 19), SERVO-phase regression of pitch on
horizontal acceleration: **pitch_gain = 1.87 deg/(m/s^2) = 0.033 rad per
m/s^2**, R^2 = 0.55. The global fit is flat (R^2 ~ 0) because HOLD (still) and
the initial dive (23 deg) swamp it; the SERVO phase is where the coupling
shows. This is well below the expected 5-10 and is attenuation-biased low (10 Hz
diff of a noisy velocity; the reverse-regression bound is unbounded). Accepted
1.87 per review, with the acceptance test as arbiter.

### Harness now exhibits attitude (Part 1)
The point mass gained a steady-state pitch/roll model
(`pitch = -pitch_gain*a_cmd(1)`, `roll = +pitch_gain*a_cmd(2)`,
`src/eul_to_quat.m`) and a second-order underdamped horizontal plant
(zeta 0.25, wn 2, `P.vmax_h` 0.3 -> 1.0). The P-only velocity command was
closed-loop UNSTABLE on that plant (it broke the sweep entirely) — the real
outer loop is a PD (audit sys_1323), so velocity feedback
(`vd = speed_gain*err - kd*vel`) was added; kd sits near the stability boundary
(1.1) because with the measured gain the coupling is marginal.

**Part 1.3 — split verdict.** *Acceptance test FAILED:* pre-freeze (freeze
disabled) seed 2 sustains an oscillation (SERVO 15-300 s, never latches,
peak 0.45 m; the old level harness converges), but the harness does **not**
reproduce the attitude-coupling mechanism: increasing pitch_gain 3 -> 5
*reduced* the ring, which is a weakly-damped *plant* oscillation, and the
estimate only wobbles ~5 cm against 5.41 m cumulative in the real SERVO.
*Harness improvement SUCCEEDED:* under the deterministic renderer the pitch
harness beats the level one — **median 2.88 cm vs 3.64 cm** on seeds 1-20, and
2.88 cm again on the holdout, identical across tuning and holdout seed sets
(the strongest stability signal in the comparison). **Evidence caveat:** the
ring-amplitude diagnostic was measured under `getframe` and is therefore weak.
It does not carry the acceptance conclusion — the loop-gain argument is
arithmetic and survives: with the measured gain the coupling loop gain is ~0.17
(pitch_gain * lever * accel-per-error = 0.033 * 1.3 * 4) vs ~1.3 in Simscape
(inner loop P=30), too weak to sustain; the ±5 cm vs 5.41 m wobble gap is two
orders of magnitude and renderer-independent. The pitch model is steady-state
(no rotational dynamics) — stated limitation.

**Part 1.4 baseline (freeze re-enabled, 20 seeds):** under the deterministic
(print) renderer, **median 2.88 cm, mean 2.72, max 3.38**. (The getframe-era
3.10 / 19.4 and a re-run's 25.7 were renderer noise — see Renderer
non-determinism below.) The median did NOT regress vs the old 3.22 cm.

### Nadir gate -> inverse-variance weighting (Part 2)
The gate's original justification (top-face parallax) no longer applies:
`plane_z = 1.85` removed it — **confirmed under print: intercept 0.0240 m at
the floor plane vs -0.0057 m at the cube-centre plane** (the parallax fix is
the headline estimation result). The off-nadir slope is real and survives print
(0.0006-0.0010 m/px), so the tie below is not "no penalty existed". The
weighting (`w = cos^2(theta)`, inverse-variance) is kept behind `P.use_weighting`
(default **off** — the gate ships).

**Part 2.1 (seeds 1-20, print renderer):** weighting **20/20, median 2.97 cm,
mean 2.98, max 3.96** vs the gate under the same renderer (median 2.88, max
3.38). **Statistically indistinguishable** — the standard error of a median at
this sample size is comparable to the 0.1 cm gap; do not call either
"ahead". The apparent Part 2 benefit under getframe (tail 19.4 -> 7.8 cm) was
renderer noise. 2.2 grid skipped.

**Part 2.3 holdout (seeds 21-40, print renderer):** weighting 20/20, median
3.07, max 4.12; gate 20/20, median 2.88, max 3.29. On overfitting: "zero fitted
constants" is wrong — plane_z, the freeze thresholds and the weight floor were
chosen on seeds 1-20. The correct argument is distributional: the tuning median
shifted (2.97 -> 3.07) while the max held (3.96 -> 4.12); overfitting inflates
tails, and this tail did not move. Seed-set variation, not overfit.

### Renderer non-determinism (correction #3)
Same config gave 19.4 then 25.7 cm — the getframe instrument was unreliable.
**Direct test (run-to-run, whole frame sequence hashed twice):** seed 2 is
stable even under getframe (456/456 identical hashes, same error), but seed 14
is not (434/434 frames, DIFFERENT hashes, errors 0.0287 vs 0.0249). So the
failure is confirmed as run-to-run getframe/OpenGL variance on borderline
seeds — a within-run stale-frame check found zero duplicates and cannot detect
this. Switched `camera('render')` to `print(fig,'-RGBImage')` with
`PaperPosition [0 0 w/100 h/100]` + `-r100` + a normalized axes (a pixel-sized
axes leaves the OS title-bar strip in the print, widening the horizontal FOV
~2.3 px; plain print uses the paper size and resampling distorts ~1.4 px).
Calibration held to sub-pixel (320x240 +0.3 px, 160x120 +0.1 px); determinism
verified (seeds 2, 14 give identical hashes and errors across runs).
**Scoped claim:** under print, the tails that were actually re-run (old harness
1-20, gate 1-20 and 21-40, weighting 1-20 and 21-40) all disappear. The
confirmed getframe non-determinism plausibly explains this via freeze
amplification (a perturbed sample locked in at the freeze instant), but that
link is inferred, not demonstrated; print also differs in rasterisation and
anti-aliasing, so some of the change may be image quality.

### Part 3 — Simscape confirmation
Seed 5 (not 2 or 19), 300 s, committed model, final weighting config:
SWEEP->SERVO->HOLD, latched 144.4 s, frozen estimate 2.2 cm from truth,
|pos-cube| 9.6 cm at latch, speed 1.2 cm/s. This is what makes Part 2 stand:
the weighting config is validated on the real plant (it does not show weighting
beats gate on the plant — only that it works; given the offline equivalence
under print, that is the honest claim).

**Final-model verification (shipped gate, closes the loop):** seed 2, 300 s, on
the committed 75-wide model with `P.use_weighting = false` (the shipped
default): SWEEP->SERVO->HOLD, latched 61.7 s, frozen estimate **3.1 cm** from
truth, |pos-cube| 4.5 cm at latch, speed 0.3 cm/s. The submitted model is
directly exercised with the gate and latches within the offline distribution
(median 2.9, max 3.4 cm).

### Model plumbing changes
The estimation state is 68 wide (buf 30 + wbuf 10), so the Simulink Mission
block is 75 wide and the Unit Delay is 68 (`sim/build_mission_blocks.m` is the
single builder, an idempotent ensure/in-place-update; `tools/apply_mods.m`
calls it). Both the gate and the weighting share this layout; `P.use_weighting`
(default **false** = gate, SHIPPED) selects between them, so the model needs no
change to ship the gate.

---

## Final results

- **Headline:** a non-deterministic renderer (`getframe`) produced apparent
  structure — a bimodal split and a long tail — that motivated the weighting
  work. The non-determinism is confirmed and plausibly explains the tail via
  freeze amplification, but that link is inferred, not demonstrated; the
  deterministic renderer is preferred regardless. The parallax fix is the real
  estimation result, confirmed under print. Lesson: verify a measurement
  repeats before reasoning about it.
- **Bias/parallax (deterministic print renderer, seed 2):** intercept 0.0240 m
  at the floor plane vs -0.0057 m at the cube-centre plane; off-nadir slope
  0.0006-0.0010 m/px (real, not a renderer artifact).
- **Shipped config = hard nadir gate** (both deliverable Simscape runs used it;
  weighting equivalent behind `P.use_weighting`). Print renderer, seeds 1-20:
  20/20, median 2.88 cm, max 3.38; holdout 21-40: median 2.88, max 3.29. The
  weighting is statistically indistinguishable (2.97/3.96 and 3.07/4.12).
- Simscape runs (existence proof), 300 s, 320x240: seed 2, seed 19 (gate) and
  seed 5 (weighting, pre-flag) — all SWEEP->SERVO->HOLD, frozen estimate within
  ~2.2 cm of truth. **Final-model verification (shipped gate, seed 2):**
  latched 61.7 s, estimate 3.1 cm — the submitted model itself is exercised
  and latches.
- No controller parameter was touched. The zeroed linear damping (audit L37) is
  the root of the near-hover ring and the reason the offline harness diverges
  from the plant.

### Reproduce (current config)

```matlab
addpath('sim');
offline_sim(1:20, 600)          % tuning sweep, gate (shipped) -> out/sweep_offline.csv
offline_sim(21:40, 600)         % holdout sweep
offline_sim(1:20, 600, struct('use_weighting', true))   % weighting comparison
acceptance_13                   % Part 1.3 pre-freeze traces (fails, see report)
fit_pitch_gain                  % Part 0 pitch-gain fit
bias_diag(2, 2.0); bias_diag(2, 1.85)   % parallax/bias check
diag_frames(2)                  % stale-frame hash check
diag_determinism                % run-to-run determinism (print: identical)
make_experiment_plots           % experiment-report figures (print renderer)
make_config_compare             % config boxplot -> out/experiments/config_compare.png
check_committed(2, 'out/run_seed2_shipped.mat')   % Simscape, shipped gate (verification)
```

The renderer is now deterministic (`print` in `camera('render')`); getframe-era
offline numbers are superseded by the print re-runs in the report.

Experiment blow-by-blow, plots and dead ends: `notes/experiment_report.md` and
`out/experiments/`.

## Simscape deliverable runs (seeds 2 and 19)

Chosen from the sweep: seed 2 = worst-cluster hard case, seed 19 = best clean case.
Both at 300 s, full 320×240, fast_reject off, mlog-captured.

| | seed 2 (cube −0.77, −5.69) | seed 19 (cube −4.83, 3.13) |
|---|---|---|
| first detection | t = 15.2 s (sweep) | t = 121.4 s (sweep) |
| HOLD latched | t = 71.9 s | t = 139.9 s |
| frozen estimate vs truth | 2.3 cm | 2.2 cm |
| |pos−cube| at latch | 8.6 cm | 8.1 cm |
| |pos−cube| at t=300 | 2.4 cm | 2.3 cm |
| speed at latch | 1.0 cm/s | 0.9 cm/s |

Both runs: SWEEP→SERVO→HOLD, mode trace [1 2 3], StopEvent ReachedStopTime. The vehicle
latches within the 10 cm aligned radius, then continues to settle to ~2.4 cm over the
cube and holds there (the undamped plant does not wander off). The 8.1–8.6 cm at latch is
the aligned radius, not a target-estimate error — the frozen estimate is within 2.3 cm of
truth in both cases.

### Frame rendering flakiness (found producing the six PNGs)

`getframe` can return a stale framebuffer right after `campos`/`camtarget` changes — not
just the first frame of a session. Re-rendering the "settled" pose for seed 19 gave the
cube 50 px off centre on one call and 8 px on the next for the identical pose. The six
frames are therefore rendered up to several times and **verified** against the geometric
projection of the cube centre before saving (`render_verified` in sim/make_frames.m).
This is a presentation artefact only; the in-sim Camera block is unaffected (it renders
every 0.1 s, so the stale frame is a single discarded sample that the detector's 15-of-20
history filters).

## Remaining limitation (write-up)

The residual ~0.0007 m/px slope in the bias-vs-off-nadir scatter is plane_z-independent
and consistent with the detected centroid being pulled by the cube's side faces under
perspective (the image centroid of a perspective-projected cube is not the projection of
its centre). The freeze point therefore decides whether a seed lands in the clean cluster
or the ~8 cm cluster. The fix — a nadir-weighted mean at freeze instead of the last 10
samples — is stated but not implemented; both clusters are inside the 15 cm latch
tolerance, and the vehicle's own 10 cm aligned radius dwarfs the difference.

---

## Write-up (the 1–2 page deliverable)

### The headline

A non-deterministic renderer produced apparent structure in the error
distribution — a bimodal split and a long tail — that motivated two rounds of
algorithm work. The non-determinism is confirmed (getframe gives different
frames across runs on at least one seed, seed 14) and plausibly explains the
tail through freeze amplification, but that link is inferred, not demonstrated:
a perturbed frame is ~0.4 mm of shift, two orders of magnitude below the ~4 cm
gap, and print also differs from getframe in rasterisation and anti-aliasing.
The deterministic renderer is preferred regardless. The lesson stands on its
own: **verify that a measurement repeats before reasoning about what it
shows**; one repeated sweep on day one would have caught it.

The camera read its frames with `getframe`, which samples the on-screen OpenGL
framebuffer. The same configuration gave 19.4 cm then 25.7 cm on the worst
seed. A frame-hash test found no stale frames *within* a run, but hashing the
whole frame sequence across two runs showed seed 14 producing different
images for the same poses — genuine run-to-run rendering variance that flipped
near-threshold detections and moved the freeze point. Switching the renderer
to `print(fig,'-RGBImage')` (offscreen, deterministic; calibrated to
sub-pixel) made runs reproducible. What survives is a simpler story, below.

### What I built

A bottom camera that lets the HornetXII AUV see the seafloor, find a red cube
on it, and settle over it. The camera is a software render: a hidden MATLAB
figure draws the tiled seafloor and the cube once, then per frame orients a
pinhole camera from the vehicle's NED pose (z-down) and grabs a 320×240 image
(now via deterministic `print`, not `getframe`). Two renderer fixes were
required: MATLAB's graphics camera is horizontally mirrored versus the NED
convention (`fliplr`), and the render must reproduce the design focal length —
`camva` is MATLAB's vertical view angle, set so the render matches `fx=160`,
verified to sub-pixel with markers at known offsets.

The perception→guidance pipeline is **detection → gated back-projection → EMA
→ freeze**:

- **Detection** (`detect_red_blob.m`): a ratio mask `R>1.6G, R>1.6B` with a
  floor of `R>80` finds the red blob and returns its pixel centroid. No
  toolbox functions.
- **Back-projection** (`backproject_to_floor.m`): the pixel, the calibrated
  intrinsics, the camera pose, and the known horizontal plane define exactly
  one NED point. The ray is intersected with `z = 1.85` — the cube-CENTRE
  depth, not the floor — because the detected centroid sits on the cube's top
  face, half a cube-side above the floor; intersecting the floor overestimates
  range. **The parallax correction is the headline estimation result, and it
  survives the renderer fix: under the deterministic renderer the near-nadir
  bias is 2.4 cm at the floor plane and sub-cm (0.6 cm) at the cube-centre
  plane.**
- **Nadir gate** (shipped): only samples within 0.45×image-width of the image
  centre feed the estimate. Off-nadir samples carry an error-amplification
  bias that grows with viewing angle (the off-nadir slope is real, ~0.001
  m/px, and survives the renderer fix); they still count toward "cube seen",
  they just never corrupt the position. An alternative, more principled
  `cos^2` inverse-variance weighting (admit every sample scaled by its
  quality) is implemented behind `P.use_weighting` and is statistically
  indistinguishable from the gate under the deterministic renderer — it did
  not earn its place once the measurement was clean, so the gate ships.
- **EMA + freeze**: accepted samples smooth into an exponential moving average
  (`ema=0.30`). Once ≥10 near-nadir samples exist AND the vehicle is within
  0.2 m horizontally, the estimate locks to the **mean of the last 10**
  back-projections. Freezing is what makes the real vehicle settle: a live
  estimate depends on attitude, and deceleration pitch at 1.2 m altitude
  shifts the floor intersection ~10 cm, which re-commands acceleration and
  rings the (zero-damping) plant.

Guidance is a three-state FSM in `mission_step.m`: **SWEEP** (boustrophedon
over the ±6 m box, 1.8 m track spacing < 0.7× the ~3 m swath at 1.5 m
altitude) → **SERVO** (drive to the frozen estimate at settle altitude) →
**HOLD** (latched). **"Found it and aligned"** is precise in `aligned()`: 15
of the last 20 frames valid, a finite estimate, within 10 cm of it
horizontally, speed under 5 cm/s, altitude held within 10 cm, all for 3 s.

### What I tried that didn't work

- **The renderer itself** — the biggest one. `getframe` was confirmed
  non-deterministic across runs (seed 14), which plausibly explains the bimodal
  error split and long tail via freeze amplification (inferred, not
  demonstrated). Switched to the deterministic `print` renderer; the tails
  disappeared and the gate/weighting comparison became a dead heat.
- **The vehicle converged but never settled** (first Simscape attempt): it
  rang around the cube and never latched HOLD while the no-attitude harness
  latched every time. Back-projection depends on attitude; a moving estimate
  re-commanded acceleration into the undamped plant. Fix: freeze the estimate.
- **The freeze regressed offline accuracy**: freezing early captured biased
  samples. Fixed by locking the *mean of the last 10* back-projections and
  setting the back-projection plane to the cube centre (the bias-vs-off-nadir
  scatter, now confirmed under the deterministic renderer).
- **A tighter nadir gate (0.30×width) starved the estimate** (measured under
  the old renderer); 0.45×width restores 20/20.
- **A harness attitude model**: added to reproduce the Simscape pre-freeze
  ring. The acceptance test failed — the harness showed a weakly-damped plant
  oscillation, not the attitude coupling; with the measured pitch gain the
  coupling loop gain (~0.17) is too low against Simscape's (~1.3). It did,
  however, improve the mission: median error 2.88 cm vs the level harness's
  3.64 cm, stable across tuning and holdout seed sets.
- **Video Viewer / image signals**: avoided — the image never becomes a
  Simulink signal (a documented silent sim-killer and an unlicensed toolbox).

### Result

Offline (deterministic renderer, shipped gate): **20/20 latch, median 2.9 cm,
max 3.4 cm** (seeds 1-20), holdout 21-40: median 2.9 cm, max 3.3 cm. Three
Simscape runs (300 s, 320×240) — seeds 2, 19 (gate) and seed 5 (weighting,
pre-flag) — all SWEEP→SERVO→HOLD, frozen estimate within ~2.2 cm of truth,
vehicle settles and holds. The bimodal split that dominated the earlier
analysis was a renderer artifact; the parallax correction is the real fix.

### What I'd do with two more weeks

1. **A physically motivated harness.** The loop-gain arithmetic (measured pitch
   gain × audited inner-loop P=30) says the harness under-represents the
   attitude coupling; a plant whose loop gain matches Simscape's would be
   worth tuning against.
2. **Revisit the audit's zeroed added-mass and linear damping** — they are why
   the vehicle rings near hover and why the harness and plant diverge.
3. **Steer toward off-nadir sightings during SWEEP** — the bearing to the cube
   is less biased than the range; curving the track would cut search time.

### Model audit (not fixed, by design)

Zeroed added mass and linear damping (L34/L37), a 5.8 N net buoyancy
compensated by feedforward, outer-loop PDs with a silently-ignored I gain, and
a 100-tile floor named 1–110. Retuning is out of scope; the undamped plant is
the root of the near-hover ring.

### Reproduce

```matlab
addpath('sim');
offline_sim(1:20, 600)          % 20-seed sweep, gate (shipped)
run_simscape_seed(2, 300)       % Simscape seed 2 -> out/run_seed2.mat (~10 min)
run_simscape_seed(19, 300)      % Simscape seed 19 -> out/run_seed19.mat
make_deliverables               % plots + six frames from the mlog traces
```

Model wiring: `tools/apply_mods.m` (idempotent; see `sim/build_mission_blocks.m`).



## TODO (handoff to next session) — ALL COMPLETED, see Session 2 below

1. `src/camera.m` — intrinsics/pose/render (pose maths given in task; assert
   `R_nc*[0;0;1]==[0;0;1]` at q=[1 0 0 0], pos=[0;0;0.5]); calibrate `camva` once
   (ratio method); render frame to `out/frame_test.png` from 1.5 m up.
2. `src/detect_red_blob.m` — ratio mask `(R>80)&(R>1.6G)&(R>1.6B)`, min 20 px; upgrade
   to largest-connected-component only if a two-blob failure shows up (log it).
3. `src/backproject_to_floor.m` — ray-plane; note top-face bias (goes to zero overhead).
4. `src/mission_step.m` — SWEEP→SERVO→HOLD FSM, `sweep_waypoint` boustrophedon.
   Water is 2 m deep, altitude cap ~1.5 m → ~3 m swath at 90° HFOV; track spacing < 0.7×swath.
   Seed places cube in ±6 m; floor spans ±10 m — search box decision to state in write-up.
5. `sim/offline_sim.m` — point-mass harness, 10 Hz camera, 0.3/0.15 m/s clamps,
   20-seed sweep → `out/sweep_offline.csv`. GATE: ≥8/10 seeds latch HOLD, error < 0.15 m.
6. `sim/sim_camera_step.m` + 2 manual model edits (Camera Interpreted MATLAB Fcn,
   **Sample time 0.1 — never -1**; Mission MATLAB Function + Unit Delay; leave
   Constant1 disconnected but in place). Two Simscape seed runs.
7. Deliverables: CSV + 3 plots + 6 PNG frames + this worklog as 1–2 page write-up
   (failures section required).
