function make_deliverables()
%MAKE_DELIVERABLES  Produce the three plots and six camera frames.
%
%   Reads out/run_seed2.mat and out/run_seed19.mat (mlog channel 'm' with
%   columns [t pos(3) vel(3) quat(4) valid u v tgt(3) sp(3) mode]) and
%   writes to out/:
%     plot_traj_seedN.png    NED trajectory + sweep path + true cube
%     plot_detect_seedN.png  detection validity + pixel centroid vs time
%     plot_est_seedN.png     estimated cube position converging on truth
%     frame_first_seedN.png, frame_servo_seedN.png, frame_settled_seedN.png
    addpath(genpath(fileparts(fileparts(mfilename('fullpath')))));
    seeds = [2 19];
    for s = seeds
        S = load(fullfile('out', sprintf('run_seed%d.mat', s)));
        m = S.S.m;
        t    = m(:,1); pos = m(:,2:4); vel = m(:,5:7); quat = m(:,8:11);
        valid = m(:,12); u = m(:,13); v = m(:,14);
        tgt = m(:,15:17); sp = m(:,18:20); mode = m(:,21);

        Environment.target.seed = s; VehicleParameters;
        cube = Environment.target.xy(:);
        P = mission_defaults();

        % ---- plot 1: NED trajectory + sweep path + true cube
        fh = figure('Visible','off','Position',[100 100 560 500]);
        wp = sweep_waypoints(P);
        plot(wp(1,:), wp(2,:), 'Color',[0.7 0.7 0.7], 'LineWidth',1); hold on;
        plot(pos(:,1), pos(:,2), 'b', 'LineWidth',1.5);
        plot(cube(1), cube(2), 'r^', 'MarkerSize',12, 'MarkerFaceColor','r');
        cols = [1 2 3]; mkc = {[0.3 0.3 0.3],[0 0.6 0],[0.8 0 0.8]};
        for c = 1:3
            ii = find(mode==c, 1, 'first');
            if ~isempty(ii)
                plot(pos(ii,1), pos(ii,2), 'o', 'Color',mkc{c}, 'MarkerFaceColor',mkc{c}, 'MarkerSize',5);
            end
        end
        plot(pos(1,1), pos(1,2), 'go', 'MarkerFaceColor','g', 'MarkerSize',7);
        plot(pos(end,1), pos(end,2), 'k^', 'MarkerSize',9);
        xlabel('north x (m)'); ylabel('east y (m)'); grid on; axis equal;
        legend({'sweep path','vehicle','cube','sweep','servo','hold','start','end'},'Location','best');
        title(sprintf('seed %d: NED trajectory', s));
        force_light_axes(fh);
        print(fh, sprintf('out/plot_traj_seed%d.png', s), '-dpng'); close(fh);

        % ---- plot 2: detection validity + pixel centroid vs time
        fh = figure('Visible','off','Position',[100 100 720 460]);
        subplot(2,1,1);
        stairs(t, valid, 'k', 'LineWidth',1);
        ylim([-0.1 1.1]); ylabel('detection valid'); grid on;
        subplot(2,1,2);
        plot(t, u, 'b'); hold on; plot(t, v, 'r');
        xlabel('t (s)'); ylabel('pixel centroid'); grid on;
        legend({'u','v'},'Location','best');
        title(sprintf('seed %d: detection validity and pixel centroid vs time', s));
        force_light_axes(fh);
        print(fh, sprintf('out/plot_detect_seed%d.png', s), '-dpng'); close(fh);

        % ---- plot 3: estimate converging on truth
        fh = figure('Visible','off','Position',[100 100 720 320]);
        plot(t, tgt(:,1), 'b'); hold on; plot(t, tgt(:,2), 'r');
        plot(t, cube(1)*ones(size(t)), 'b--'); plot(t, cube(2)*ones(size(t)), 'r--');
        xlabel('t (s)'); ylabel('estimated cube x,y (m)'); grid on;
        legend({'est x','est y','truth x','truth y'},'Location','best');
        title(sprintf('seed %d: estimated cube position converging on truth (%.2f, %.2f)', s, cube(1), cube(2)));
        force_light_axes(fh);
        print(fh, sprintf('out/plot_est_seed%d.png', s), '-dpng'); close(fh);

        % ---- six frames: first detection / mid-servo / settled
        scene = struct('floor_z',Environment.seafloordepth,'tile_side',Environment.seafloortileside, ...
                       'cube_pos',Environment.target.pos,'cube_side',Environment.target.side, ...
                       'cube_rgb',Environment.target.colour);
        camera('reset');
        K = camera('K');
        k_first = find(valid==1, 1, 'first');
        sv = find(mode==2); k_servo = sv(round(numel(sv)/2));
        k_settle = numel(t);
        ks = [k_first, k_servo, k_settle];
        tags = {'first','servo','settled'};
        for i = 1:3
            k = ks(i);
            [R_nc, t_n] = camera('pose', pos(k,:).', quat(k,:), [0;0;0.05]);
            img = camera('render', R_nc, t_n, K, scene);
            imwrite(img, sprintf('out/frame_%s_seed%d.png', tags{i}, s));
            fprintf('seed %d: %s frame at t=%.1f s, mode %d\n', s, tags{i}, t(k), mode(k));
        end
        camera('reset');
    end
end

function wp = sweep_waypoints(P)
    xmin=P.sweep_box(1); xmax=P.sweep_box(2); ymin=P.sweep_box(3); ymax=P.sweep_box(4);
    n_line = floor((ymax-ymin)/P.track_spacing)+1;
    wp = zeros(2, 2*n_line);
    for k = 1:2*n_line
        li = min(floor((k-1)/2), n_line-1);
        y = min(ymin + li*P.track_spacing, ymax);
        if mod(li,2)==0, x = xmin + (mod(k,2)==0)*(xmax-xmin);
        else,            x = xmax - (mod(k,2)==0)*(xmax-xmin); end
        wp(:,k) = [x; y];
    end
end
