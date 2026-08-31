function P = mission_defaults()
%MISSION_DEFAULTS  The starting parameter set for the search mission.
%
%   All thresholds live in the P struct so they can be swept (see task
%   Step 5).  Used by src/mission_step.m and the offline harness.
    P.dt=0.1; P.ema=0.30; P.mount=[0;0;0.05]; P.K=camera('K');
    P.search_z=0.5; P.settle_z=0.8; P.settle_alt=1.2; P.floor_z=2.0;
    % Intersect the back-projection at the cube-CENTRE plane, not the floor.
    % The detected centroid sits on the cube's top face, half a cube-side
    % above the floor; intersecting the floor overestimates the horizontal
    % offset.  Measured on seed 2: plane_z=2.0 gives a 2.4 cm constant bias
    % (intercept of the bias-vs-off-nadir scatter), plane_z=1.85 kills it
    % (intercept 0.3 cm).  A residual ~0.0007 m/px slope remains --
    % a perspective-centroid artifact, plane_z-independent (see worklog).
    P.plane_z = 2.0 - 0.30/2;      % = cube centre depth; cube side is 0.30 m
    P.use_weighting = false;       % SHIPPED: hard nadir gate.  cos^2 inverse-
                                   % variance weighting is equivalent under a
                                   % deterministic renderer; enable to test.
    P.wp_tol=0.20; P.settle_hold=3.0;
    % Search box: the seed draws the cube uniformly in NED xy in +/-6 m
    % (rand*12-6), so a +/-6 m box guarantees the cube is inside it.  The
    % floor spans +/-10 m, so there is 4 m of margin on every side.
    % Track spacing 1.8 m < 0.7 x the 3 m camera swath at 1.5 m altitude,
    % giving >=1.2 m of overlap between adjacent passes.
    P.sweep_box = [-6 6 -6 6]; P.track_spacing = 1.8;
end
