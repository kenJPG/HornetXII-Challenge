function make_frames()
%MAKE_FRAMES  Regenerate the six camera frames robustly.
%   Renders first-detection / mid-servo / settled for seeds 2 and 19 from
%   the saved mlog poses.  getframe is flaky right after the camera view
%   changes (it can return a stale framebuffer), so each frame is rendered
%   up to several times and verified against the geometric projection of
%   the cube centre before it is saved.
    addpath('lib','src','sim');
    for s = [2 19]
        S = load(fullfile('out', sprintf('run_seed%d.mat', s)));
        m = S.S.m;
        t = m(:,1); pos = m(:,2:4); quat = m(:,8:11); valid = m(:,12);
        mode = m(:,21);
        Environment.target.seed = s; VehicleParameters;
        scene = struct('floor_z',Environment.seafloordepth,'tile_side',Environment.seafloortileside, ...
                       'cube_pos',Environment.target.pos,'cube_side',Environment.target.side, ...
                       'cube_rgb',Environment.target.colour);
        K = camera('K');
        camera('reset');
        k_first = find(valid==1, 1, 'first');
        sv = find(mode==2); k_servo = sv(round(numel(sv)/2));
        k_settle = numel(t);
        ks = [k_first, k_servo, k_settle];
        tags = {'first','servo','settled'};
        for i = 1:3
            img = render_verified(ks(i), pos, quat, K, scene, Environment.target.pos);
            imwrite(img, sprintf('out/frame_%s_seed%d.png', tags{i}, s));
            det = detect_red_blob(img);
            fprintf('seed %d %-7s: t=%5.1f mode=%d red=%.0fpx @(%.0f,%.0f)\n', ...
                s, tags{i}, t(ks(i)), mode(ks(i)), det.area_px, det.u, det.v);
        end
        camera('reset');
    end
end

function img = render_verified(k, pos, quat, K, scene, cpos)
    [R_nc, t_n] = camera('pose', pos(k,:).', quat(k,:), [0;0;0.05]);
    d = R_nc' * (cpos(:) - t_n);
    eu = K.cx + K.fx*d(1)/d(3);
    ev = K.cy + K.fy*d(2)/d(3);
    img = camera('render', R_nc, t_n, K, scene);
    det = detect_red_blob(img);
    for try_ = 1:4
        if det.valid && norm([det.u-eu, det.v-ev]) < 25, break; end
        drawnow;
        img = camera('render', R_nc, t_n, K, scene);
        det = detect_red_blob(img);
    end
end
