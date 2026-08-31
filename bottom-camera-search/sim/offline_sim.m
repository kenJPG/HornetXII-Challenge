function [T, outs] = offline_sim(seeds, T_max, P_over)
%OFFLINE_SIM  Fast point-mass harness for the bottom-camera search.
%
%   Runs the REAL camera (src/camera.m render), detector, back-projection
%   and mission FSM at 10 Hz while a point-mass vehicle integrates toward
%   each mission_step setpoint.  Since the Part-1 rework the vehicle has an
%   attitude (pitches/rolls with commanded acceleration, pitch_gain from the
%   Simscape log) and an underdamped second-order horizontal plant, so the
%   harness can exhibit the attitude-coupled oscillation the real plant
%   shows.  The Simscape model runs ~2 s wall clock per simulated second;
%   this runs a 300 s mission in tens of seconds so the logic can be tuned
%   here.
%
%   offline_sim()              sweep seeds 1:20, 300 s each
%   offline_sim(1:20, 600)     custom horizon
%   offline_sim(3)             single seed
%   offline_sim(1:20, 300, P)  merge a P-override struct (e.g.
%                              struct('freeze_nbk', inf) to disable the
%                              freeze for the Part 1.3 acceptance test)
%   [T, outs] = offline_sim(..)  outs is a cell array of per-seed run
%                              structs including the full .tr trace
%                              [t pos(3) tgt(3) vel(3) quat(4) mode].
%
%   Writes out/sweep_offline.csv with one row per seed.
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(root); addpath(fullfile(root,'lib')); addpath(fullfile(root,'src'));
    if nargin < 1 || isempty(seeds), seeds = 1:20; end
    if nargin < 2 || isempty(T_max), T_max = 300; end
    if nargin < 3, P_over = struct(); end
    if ~exist(fullfile(root,'out'),'dir'), mkdir(fullfile(root,'out')); end

    rng(0);                                  % deterministic seed-independent noise
    col = {'seed','latched','t_first','t_latch','err_final_m','t_final'};
    R = []; outs = {};
    for s = seeds(:)'
        out = run_one_seed(s, T_max, root, P_over);
        R = [R; [s, out.latched, out.t_first, out.t_latch, out.err_final, out.t_final]];
        outs{end+1} = out;
        fprintf('seed %2d: %s  t_first=%6.1f  t_latch=%6.1f  err=%.3f m\n', ...
                s, string(out.latched), out.t_first, out.t_latch, out.err_final);
    end
    T = array2table(R, 'VariableNames', col);
    writetable(T, fullfile(root,'out','sweep_offline.csv'));
    e = T.err_final_m;
    fprintf('\nGATE: %d/%d seeds latched.\n', sum(T.latched), height(T));
    fprintf('err: median=%.4f mean=%.4f min=%.4f max=%.4f m, NaN=%d\n', ...
            median(e,'omitnan'), mean(e,'omitnan'), min(e,[],'omitnan'), ...
            max(e,[],'omitnan'), sum(isnan(e)));
end

function out = run_one_seed(seed, T_max, root, P_over)
    Environment.target.seed = seed;
    VehicleParameters;
    P = mission_defaults();
    P.T_max = T_max;
    P.tau = 0.5; P.speed_gain = 2.0;         % point-mass approach dynamics
    P.vmax_h = 1.0; P.vmax_v = 0.15;         % speed clamps (Simscape cruises ~1 m/s)
    % Part-1 harness: attitude from measured Simscape pitch gain (SERVO-phase
    % fit, 1.87 deg/(m/s^2); see fit_pitch_clean.m) and an underdamped
    % second-order horizontal plant (zeta 0.25, wn 2 rad/s).  legacy=true
    % restores the old level first-order point mass for comparison plots.
    P.pitch_gain = deg2rad(1.87);
    P.zeta = 0.25; P.wn = 2.0; P.legacy = false; P.freeze_nbk = 10;
    % Velocity feedback (D term) in the velocity command.  The real outer
    % loop is a PD (P=1, D=1, audit sys_1323); a P-only command on the
    % underdamped plant is closed-loop UNSTABLE (Routh: 2*zeta*wn*wn^2 <
    % K_p*wn^2), which limit-cycles the harness and breaks the sweep.  kd is
    % set near the stability boundary (kd>1): at the faithful kd=2 the
    % estimate-loop gain with the measured pitch_gain (1.87 deg/(m/s^2)) is
    % < 1 and the pre-freeze ring decays to a latch, which does NOT reproduce
    % the Simscape pre-freeze non-convergence; at kd=1.1 the coupling sustains
    % a ~0.4 m limit cycle (Part 1.3).  The real inner loop (P=30, D=6)
    % carries the actual velocity feedback; kd here is the harness's lumped
    % representation of it.
    P.kd = 1.1; if P.legacy, P.kd = 0; end
    if ~isempty(P_over)
        f = fieldnames(P_over);
        for k = 1:numel(f), P.(f{k}) = P_over.(f{k}); end
    end
    % Sweep statistics use a 160x120 render (the detector and back-projection
    % are angular, so fx scales with resolution and results are equivalent)
    % plus geometric fast-reject: project the cube centre before rendering
    % and skip the frame when it is well outside the image.  Most of a sweep
    % is empty floor, so this cuts the render count by ~95 %.  This is
    % geometric rejection of negatives -- the harness may read the target
    % position to cull the scene, the detector/mission never do.  Deliverable
    % Simscape runs render at 320x240 with fast_reject off.
    P.K = camera('K', 90, 160, 120);
    P.fast_reject = true; P.reject_margin = 0.2;
    scene = struct('floor_z',   Environment.seafloordepth, ...
                   'tile_side', Environment.seafloortileside, ...
                   'cube_pos',  Environment.target.pos, ...
                   'cube_side', Environment.target.side, ...
                   'cube_rgb',  Environment.target.colour);
    camera('reset');
    nav = struct('pos',[0;0;0.5], 'quat',[1 0 0 0], 'vel',[0;0;0], 'vel_dot',[0;0;0]);
    st  = struct();
    det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
    tr = zeros(0, 15);
    hashes = zeros(0, 32);           % diagnostic: SHA-256 of each rendered frame
    t = 0; t_first = NaN; t_latch = NaN; status = 1;
    while t <= T_max
        [st, setpoint, status] = mission_step(st, nav, det, P);
        err = setpoint(1:3) - nav.pos;
        vd = P.speed_gain * err - P.kd * nav.vel;   % PD-style velocity command
        if abs(vd(3)) > P.vmax_v, vd(3) = sign(vd(3))*P.vmax_v; end
        vh = hypot(vd(1), vd(2));
        if vh > P.vmax_h, vd(1:2) = vd(1:2)*P.vmax_h/vh; end
        nav = harness_dyn(nav, vd, P);
        tr(end+1, :) = [t, nav.pos(:).', st.tgt(:).', nav.vel(:).', nav.quat, status];
        if det.valid && isnan(t_first), t_first = t; end
        if status == 3 && isnan(t_latch), t_latch = t; end
        if status == 3, break; end           % HOLD is latched; stop here
        [R_nc, t_n] = camera('pose', nav.pos, nav.quat, P.mount);
        if P.fast_reject                      % geometric cull of empty frames
            d = R_nc' * (scene.cube_pos(:) - t_n);
            if d(3) > 0
                u = P.K.cx + P.K.fx*d(1)/d(3);
                v = P.K.cy + P.K.fy*d(2)/d(3);
                m = P.reject_margin*P.K.width;
                if u < -m || u > P.K.width+m || v < -m || v > P.K.height+m
                    det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
                    t = t + P.dt; continue;
                end
            end
        end
        img = camera('render', R_nc, t_n, P.K, scene);
        det = detect_red_blob(img);
        if isfield(P,'record_hashes') && P.record_hashes
            hashes(end+1,:) = frame_hash(img);
        end
        t = t + P.dt;
    end
    out.latched = (status == 3);
    out.t_first = t_first;
    out.t_latch = t_latch;
    out.err_final = nan;
    if ~any(isnan(st.tgt))
        out.err_final = norm(st.tgt(1:2) - Environment.target.pos(1:2));
    end
    out.t_final = t;
    out.st = st; out.nav = nav; out.tr = tr; out.hashes = hashes;
    camera('reset');
end

function h = frame_hash(img)
%FRAME_HASH  SHA-256 of a rendered frame (diagnostic: stale-frame detection).
    md = java.security.MessageDigest.getInstance('SHA-256');
    md.update(typecast(img(:),'uint8'));
    h = uint8(typecast(md.digest(),'uint8'));
end
