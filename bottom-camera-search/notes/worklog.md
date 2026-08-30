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

## TODO (handoff to next session)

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
