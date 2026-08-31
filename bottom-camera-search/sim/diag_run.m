function diag_run(f)
%DIAG_RUN  Offline diagnosis of a Simscape mlog trace.
%   Loads out/run_seedN.mat, prints the SERVO settling metrics called for
%   by the diagnosis protocol, and writes a diagnostic plot.
    addpath(genpath('src'));
    addpath('sim');
    if nargin < 1 || isempty(f), f = 'out/run_seed2.mat'; end
    S = load(f); m = S.S.m;
    t = m(:,1); pos = m(:,2:4); vel = m(:,5:7); quat = m(:,8:11);
    valid = m(:,12); tgt = m(:,15:17); sp = m(:,18:20); mode = m(:,21);

    err   = vecnorm(pos(:,1:2) - sp(:,1:2), 2, 2);
    speed = vecnorm(vel(:,1:2), 2, 2);
    tj    = vecnorm(diff(tgt(:,1:2)), 2, 2);
    tj    = [0; tj];                          % align with t
    tj(isnan(tj)) = 0;
    tilt  = 2*acosd(min(abs(quat(:,1)), 1));  % rotation angle from quat w
    s = mode == 2;

    fprintf('min speed in SERVO:        %.3f m/s (threshold 0.05)\n', min(speed(s)));
    fprintf('target estimate movement:  %.3f m total in SERVO\n', sum(tj(s)));
    fprintf('max tilt in SERVO:         %.1f deg\n', max(tilt(s)));
    fprintf('SERVO samples: %d, HOLD samples: %d\n', sum(mode==2), sum(mode==3));
    fin = find(s,1,'last'); 
    if ~isempty(fin)
        fprintf('err at end of SERVO:      %.3f m\n', err(fin));
        fprintf('speed at end of SERVO:    %.3f m/s\n', speed(fin));
    end

    % classify the err behaviour in the last 30 % of SERVO
    si = find(s); si = si(round(0.7*numel(si)):end);
    if numel(si) > 5
        e = err(si); se = speed(si); tjv = tj(si);
        fprintf('err in last 30%% SERVO: start %.3f -> end %.3f (range %.3f..%.3f)\n', ...
                e(1), e(end), min(e), max(e));
        fprintf('err monotonic: %d (decreasing), rings: %.3f amplitude, speed settles: %d\n', ...
                all(diff(e) < 1e-4), max(e)-min(e), max(se(round(end/2):end)) < 0.06);
    end

    fh = figure('Visible','off','Position',[100 100 900 400]);
    ymax = 1.1*max([err; speed; tj]);
    plot(t, err, 'b'); hold on; plot(t, speed, 'r'); plot(t, tj, 'm');
    for k = 1:numel(t)-1
        if s(k), patch([t(k) t(k+1) t(k+1) t(k)], [0 0 ymax ymax], [0.9 0.95 1], 'EdgeColor','none'); end
    end
    legend({'pos-setpoint err','horizontal speed','target-est. movement'},'Location','northwest');
    xlabel('t (s)'); ylim([0 ymax]); grid on; title(sprintf('seed 2, modes %s', mat2str(unique(mode)')));
    force_light_axes(fh);
    print(fh, 'out/diag_seed2.png', '-dpng');
    fprintf('plot -> out/diag_seed2.png\n');
end
