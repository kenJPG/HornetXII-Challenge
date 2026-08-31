function fit_pitch_gain()
%FIT_PITCH_GAIN  Calibrate the harness pitch model from Simscape attitude.
%   Uses the committed-model mlog traces (seed 2 and seed 19) to fit
%       tilt_deg  ~  pitch_gain * |horizontal accel|
%   where tilt_deg = 2*acos(|q_w|) and accel is the crude 10 Hz finite
%   difference of horizontal speed.  Reports the gain and the fit quality,
%   and writes out/experiments/pitch_gain_fit.png.
    root = fileparts(fileparts(mfilename('fullpath')));
    outdir = fullfile(root,'out','experiments');
    if ~exist(outdir,'dir'), mkdir(outdir); end

    m = [];
    for s = [2 19]
        d = load(fullfile(root,'out', sprintf('run_seed%d_committed.mat', s)));
        m = [m; d.S.m];
    end
    % mlog layout: [t pos(3) vel(3) quat(4) valid u v tgt(3) sp(3) mode]
    quat = m(:,8:11);
    vel  = m(:,5:7);
    tilt_deg = 2*acosd(min(abs(quat(:,1)), 1));
    a_est    = [0; diff(vecnorm(vel(:,1:2), 2, 2))] / 0.1;

    c = polyfit(abs(a_est), deg2rad(tilt_deg), 1);
    yhat = polyval(c, abs(a_est));
    ss_tot = sum((deg2rad(tilt_deg) - mean(deg2rad(tilt_deg))).^2);
    ss_res = sum((deg2rad(tilt_deg) - yhat).^2);
    r2 = 1 - ss_res/ss_tot;

    fprintf('pitch_gain = %.4f rad per m/s^2 (%.2f deg per m/s^2)\n', c(1), rad2deg(c(1)));
    fprintf('intercept  = %.5f rad (%.3f deg)\n', c(2), rad2deg(c(2)));
    fprintf('max tilt observed = %.2f deg\n', max(tilt_deg));
    fprintf('fit R^2 = %.3f, n = %d (seeds 2,19 committed)\n', r2, numel(tilt_deg));

    % ---- plot 2: tilt vs accel scatter + fitted line
    fh = figure('Visible','off','Color','w','Position',[100 100 640 480]);
    scatter(abs(a_est), tilt_deg, 4, 'k', 'filled'); hold on;
    ax = gca; ax.FontSize = 11;
    xl = [0 max(abs(a_est))*1.05];
    plot(xl, rad2deg(polyval(c, xl)), 'r-', 'LineWidth', 2);
    xlabel('|horizontal accel|  (m/s^2)'); ylabel('total tilt  (deg)');
    title(sprintf('tilt vs accel (seeds 2, 19): gain = %.2f deg/(m/s^2), R^2 = %.2f', ...
        rad2deg(c(1)), r2), 'FontSize', 12);
    grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(outdir,'pitch_gain_fit.png'));
    fprintf('wrote out/experiments/pitch_gain_fit.png\n');
    fprintf('SAVE pitch_gain %.4f\n', c(1));
end
