function bias_diag(seed, plane_z)
%BIAS_DIAG  Measure the back-projection bias against off-nadir offset.
%
%   Runs one seed in the point-mass harness and, for every back-projection
%   accepted by the nadir gate, records the blob's radial offset from the
%   principal point and the per-sample error vs the true cube.  Plots
%   bias(r) and prints the slope/intercept.
    addpath('lib','src','sim');
    if nargin < 1, seed = 2; end
    Environment.target.seed = seed;
    VehicleParameters;
    P = mission_defaults();
    if nargin >= 2 && ~isempty(plane_z), P.plane_z = plane_z; end
    P.tau = 0.5; P.speed_gain = 2.0; P.vmax_h = 0.3; P.vmax_v = 0.15;
    scene = struct('floor_z',Environment.seafloordepth,'tile_side',Environment.seafloortileside, ...
                   'cube_pos',Environment.target.pos,'cube_side',Environment.target.side, ...
                   'cube_rgb',Environment.target.colour);
    camera('reset');
    nav = struct('pos',[0;0;0.5],'quat',[1 0 0 0],'vel',[0;0;0]);
    st = struct(); det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
    t = 0; r = []; bias = []; nacc = 0;
    while t <= 600
        [st, setpoint, status] = mission_step(st, nav, det, P);
        err = setpoint(1:3) - nav.pos;
        vd = P.speed_gain*err;
        if abs(vd(3)) > P.vmax_v, vd(3) = sign(vd(3))*P.vmax_v; end
        vh = hypot(vd(1),vd(2));
        if vh > P.vmax_h, vd(1:2) = vd(1:2)*P.vmax_h/vh; end
        nav.vel = nav.vel + (vd - nav.vel)*(P.dt/P.tau);
        nav.pos = nav.pos + nav.vel*P.dt;
        if status == 3, break; end
        [R_nc, t_n] = camera('pose', nav.pos, nav.quat, P.mount);
        img = camera('render', R_nc, t_n, P.K, scene);
        det = detect_red_blob(img);
        if det.valid
            off = norm([det.u-P.K.cx, det.v-P.K.cy]);
            if off < 0.45*P.K.width
                [p, ok] = backproject_to_floor(det, R_nc, t_n, P.K, P.plane_z);
                if ok
                    nacc = nacc + 1;
                    r(end+1)    = off;
                    bias(end+1) = norm(p(1:2) - Environment.target.xy(:));
                end
            end
        end
        t = t + P.dt;
    end
    camera('reset');
    fprintf('seed %d: %d accepted back-projections, cube xy=(%.2f, %.2f)\n', ...
            seed, nacc, Environment.target.xy(1), Environment.target.xy(2));
    if nacc >= 3
        c = polyfit(r, bias, 1);
        fprintf('SLOPE: %.5f m/px   INTERCEPT: %.4f m   (r range %.0f..%.0f px)\n', ...
                c(1), c(2), min(r), max(r));
        fh = figure('Visible','off','Position',[100 100 500 380]);
        scatter(r, bias, 12, 'filled'); hold on;
        rr = linspace(min(r), max(r), 100);
        plot(rr, polyval(c, rr), 'r-');
        xlabel('off-nadir offset (px)'); ylabel('back-projection error vs cube (m)');
        title(sprintf('seed %d: slope=%.5f m/px, intercept=%.4f m', seed, c(1), c(2)));
        grid on; force_light_axes(fh); print(fh, sprintf('out/bias_seed%d.png', seed), '-dpng');
        fprintf('plot -> out/bias_seed%d.png\n', seed);
    end
end
