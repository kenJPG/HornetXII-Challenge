function diag_offline(seed, T_max)
%DIAG_OFFLINE  Replay one seed in the point-mass harness with full logging
%              to see why it does or does not latch.
    addpath('lib','src','sim');
    if nargin < 2 || isempty(T_max), T_max = 600; end
    Environment.target.seed = seed;
    VehicleParameters;
    P = mission_defaults();
    P.T_max = T_max; P.tau = 0.5; P.speed_gain = 2.0;
    P.vmax_h = 0.3; P.vmax_v = 0.15;
    P.K = camera('K', 90, 160, 120); P.fast_reject = true; P.reject_margin = 0.2;
    scene = struct('floor_z',Environment.seafloordepth,'tile_side',Environment.seafloortileside, ...
                   'cube_pos',Environment.target.pos,'cube_side',Environment.target.side, ...
                   'cube_rgb',Environment.target.colour);
    camera('reset');
    nav = struct('pos',[0;0;0.5],'quat',[1 0 0 0],'vel',[0;0;0]);
    st = struct(); det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
    t = 0; logm = []; status = 1;
    while t <= T_max
        [st, setpoint, status] = mission_step(st, nav, det, P);
        err = setpoint(1:3) - nav.pos;
        vd = P.speed_gain*err;
        if abs(vd(3)) > P.vmax_v, vd(3) = sign(vd(3))*P.vmax_v; end
        vh = hypot(vd(1),vd(2));
        if vh > P.vmax_h, vd(1:2) = vd(1:2)*P.vmax_h/vh; end
        nav.vel = nav.vel + (vd - nav.vel)*(P.dt/P.tau);
        nav.pos = nav.pos + nav.vel*P.dt;
        fr = isfield(st,'freeze') && st.freeze;
        logm(end+1,:) = [t, status, nav.pos(1), nav.pos(2), st.tgt(1), st.tgt(2), fr, norm(nav.vel(1:2))];
        if status == 3, break; end
        [R_nc, t_n] = camera('pose', nav.pos, nav.quat, P.mount);
        if P.fast_reject
            d = R_nc' * (scene.cube_pos(:) - t_n);
            if d(3) > 0
                u = P.K.cx + P.K.fx*d(1)/d(3); v = P.K.cy + P.K.fy*d(2)/d(3);
                m = P.reject_margin*P.K.width;
                if u < -m || u > P.K.width+m || v < -m || v > P.K.height+m
                    det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
                    t = t + P.dt; continue;
                end
            end
        end
        img = camera('render', R_nc, t_n, P.K, scene);
        det = detect_red_blob(img);
        t = t + P.dt;
    end
    fprintf('cube xy = %.2f %.2f\n', Environment.target.xy(1), Environment.target.xy(2));
    fprintf('final status %d at t=%.1f, pos=(%.2f %.2f)\n', status, logm(end,1), logm(end,3), logm(end,4));
    fprintf('final tgt = %.2f %.2f\n', logm(end,5), logm(end,6));
    % mode transitions
    ch = find(diff(logm(:,2)) ~= 0);
    for i = 1:numel(ch)
        fprintf('  mode %d -> %d at t=%.1f (pos %.1f %.1f, tgt %.1f %.1f, freeze %d, speed %.2f)\n', ...
            logm(ch(i),2), logm(ch(i)+1,2), logm(ch(i)+1,1), logm(ch(i)+1,3), logm(ch(i)+1,4), ...
            logm(ch(i)+1,5), logm(ch(i)+1,6), logm(ch(i)+1,7), logm(ch(i)+1,8));
    end
    % behaviour in SERVO
    s = logm(:,2)==2;
    fprintf('SERVO ticks=%d, min speed in SERVO=%.3f, max |pos-tgt| drift during SERVO=%.3f\n', ...
        sum(s), min(logm(s,8)), max(vecnorm([logm(s,3)-logm(s,5), logm(s,4)-logm(s,6)],2,2)));
    camera('reset');
end
