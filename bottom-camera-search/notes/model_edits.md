# Model edits — insert the camera and mission by hand

Two blocks go into `HornetXII_Challenge.slx`. These are the only edits; everything else
lives in `src/` and `sim/`. The wiring below is exactly what `sim/run_simscape_seed.m`
builds programmatically, so if a step is ambiguous, that script is the source of truth
(open it and copy the `add_block` / `add_line` calls).

Conventions: NED z-down (floor at z=+2), quaternion `[w x y z]`. The model's `eta` output
is a **6-element bus** `[x y z φ θ ψ]` (not the 3-vector the brief assumed), `eta Q` is a
4-vector quaternion, `doteta` is a 6-element bus.

## Prerequisites

1. Open the project so `lib/` is on the path: open `HornetXIIChallenge.prj`, then
   `VehicleParameters`.
2. Add `src` and `sim` to the MATLAB path (or rely on the same addpath the scripts use):
   ```matlab
   addpath('src','sim')
   ```

## Edit 1 — Camera block (the sensor)

1. Drag an **Interpreted MATLAB Function** block (Simulink → User-Defined Functions →
   Interpreted MATLAB Function). Name it **`Camera`**.
2. Set **MATLAB function**: `sim_camera_step(u(1:3), u(4:7))`
3. Set **Output dimensions**: `4`
4. Set **Sample time**: `0.1`  ← the single most important parameter in the model.
   Left at `-1` it renders every solver step and the sim crawls to a halt.
5. Build the 7-element input and feed it. In the top-level model:
   - Branch the `eta` line out of `Simulator` port 3 (it carries a bus).
   - Convert to a vector with a **Bus to Vector** block. `Bus to Vector` is not in the
     R2026a library browser; copy the model's own `Controller/Bus to Vector1` block and
     paste it at the top level (that block already works in this model).
   - Split off `[x y z]` with a **Demux** (Simulink → Signal Routing → Demux, Outputs
     `[3 3]`); use output 1.
   - Branch `eta Q` out of `Simulator` port 2 (it is already a 4-vector).
   - **Mux** the 3-vector and the 4-vector (Mux, Inputs `2`) → 7-vector → `Camera` input.
6. The block output is `[valid; u; v; area]` (4×1). It never carries an image — the
   image never becomes a Simulink signal.

## Edit 2 — Mission block (the guidance)

1. Drag an **Interpreted MATLAB Function** block. Name it **`Mission`**.
2. Set **MATLAB function**: `mission_slx(u)`
3. Set **Output dimensions**: `65`  (`[setpoint 7; state 58]`)
4. Set **Sample time**: `0.1`
5. Build the 42-element input (a Mux, Inputs `5`):
   - `[x y z]` — the same Demux output as the Camera input (branch it).
   - `eta Q` — branch the same signal.
   - velocity `[u v w]` — branch `doteta` (Simulator port 4, a bus) → **Bus to Vector**
     (copy one again) → **Demux** `[3 3]` → output 1.
   - the `Camera` block output (4×1).
   - the 58-element state feedback from the **Unit Delay** (see below).
6. Route the output through a **Demux** with Outputs `[7 58]`:
   - Output 1 (7) → disconnect `Constant1`'s line into `Controller` port 1 and wire this
     instead. **Leave `Constant1` in place, disconnected** — the original behaviour is one
     wire away.
   - Output 2 (58) → **Unit Delay** (Simulink → Discrete → Unit Delay), Sample time `0.1`,
     Initial condition `zeros(1,58)` → back into the Mission Mux input 5.

The 58-vector is the FSM state `[mode wp settle freeze nbk tgt(3) buf(30) hist(20)]`,
carried by the Unit Delay so it is visible and loggable (a `persistent` would hide it).
NaN target/buffer slots are sentineled (−9999) inside `sim/mission_block.m` because the
Interpreted MATLAB Fcn block rejects NaN outputs.

## Verify

```matlab
Environment.target.seed = 2; VehicleParameters;
sim('HornetXII_Challenge','StopTime','30')   % vehicle should sweep, detect, enter SERVO
```

Expected: `StopEvent = ReachedStopTime`, and the mission setpoint (Controller port 1)
moves from the sweep pattern toward the cube. Seeds 2 and 19 reach HOLD (mode 3) within
300 s in the delivered runs.
