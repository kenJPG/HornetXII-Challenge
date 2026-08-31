function make_experiment_plots()
%MAKE_EXPERIMENT_PLOTS  Produce the five experiment-report figures.
%   Writes to out/experiments/.  Plot 2 (pitch_gain_fit.png) is produced by
%   fit_pitch_gain.m.
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'lib')); addpath(fullfile(root,'src')); addpath(fullfile(root,'sim'));
    od = fullfile(root,'out','experiments');
    if ~exist(od,'dir'), mkdir(od); end
    fs = 11;

    % ---- Plot 1: pre-freeze |pos-tgt| oscillation, old vs new harness + Simscape
    a = load(fullfile(od,'tr_prefreeze_legacy.mat')); t2 = a.tr2;
    b = load(fullfile(od,'tr_prefreeze_new.mat'));    t1 = b.tr1;
    c = load(fullfile(od,'prefreeze_simscape_seed2.mat')); ms = c.S.m;
    e_leg = vecnorm(t2(:,2:3)-t2(:,5:6),2,2);        % [t pos tgt ...]
    e_new = vecnorm(t1(:,2:3)-t1(:,5:6),2,2);
    e_sim = vecnorm(ms(:,2:3)-ms(:,15:16),2,2);      % [t pos vel quat v uv tgt sp mode]
    fh = figure('Visible','off','Color','w','Position',[100 100 700 430]);
    plot(t2(:,1), e_leg, 'Color',[0.6 0.6 0.6], 'LineWidth',1.2); hold on;
    plot(t1(:,1), e_new, 'b-', 'LineWidth',1.4);
    plot(ms(:,1), e_sim, 'r-', 'LineWidth',1.2);
    yline(0.855, 'r--', 'Simscape +/-0.855 m');
    xlabel('t (s)'); ylabel('|pos - estimate| (m)');
    legend('old level harness','pitch harness','Simscape (weighted FSM)','Location','northeast');
    title('Pre-freeze (freeze disabled): estimation loop oscillates', 'FontSize', 12);
    set(gca,'FontSize',fs); grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(od,'oscillation_before_after.png'));

    % ---- Plot 3: sorted per-seed error by config (print renderer, deterministic)
    oldT = load(fullfile(od,'sweep_old_print_1-20.mat'));   o = oldT.T.err_final_m;
    gT   = load(fullfile(od,'sweep_gate_print_1-20.mat'));  g = gT.T.err_final_m;
    wT   = load(fullfile(od,'sweep_w21_print_1-20.mat'));   w = wT.T.err_final_m;
    hT   = load(fullfile(od,'sweep_w21_print_21-40.mat'));  h = hT.T.err_final_m;
    fh = figure('Visible','off','Color','w','Position',[100 100 700 430]);
    plot(sort(o),'o-','Color',[0.5 0.5 0.5],'LineWidth',1); hold on;
    plot(sort(g),'s-','Color',[0.85 0.6 0.1],'LineWidth',1);
    plot(sort(w),'b-o','LineWidth',1.2);
    plot(sort(h),'g-^','LineWidth',1.2);
    xlabel('seed rank (sorted)'); ylabel('final |estimate - cube| (m)');
    legend('old level harness + gate (1-20)','pitch harness + gate (1-20)','pitch harness + cos^2 (1-20)','holdout 21-40','Location','northwest');
    title('Per-seed error by configuration', 'FontSize', 12);
    set(gca,'FontSize',fs); grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(od,'error_dist_by_config.png'));

    % ---- Plot 4: the weight function vs pixel offset
    fx = 160;                        % 160x120 harness intrinsics
    r = linspace(0, 140, 300);
    w2 = (1./sqrt(1+(r/fx).^2)).^2;  % cos^2
    fh = figure('Visible','off','Color','w','Position',[100 100 640 420]);
    plot(r, w2, 'b-', 'LineWidth', 2); hold on;
    % old hard gate as a step at 0.45*width = 72 px
    gthr = 0.45*160;
    plot([0 gthr gthr 140], [1 1 0 0], 'r-', 'LineWidth', 1.6);
    xline(gthr, 'r--');
    xlabel('pixel offset from image centre (px)'); ylabel('sample weight');
    legend('cos^2 (inverse-variance)', 'old hard gate (0.45 x width)', 'Location','northeast');
    title('Weight vs off-nadir offset', 'FontSize', 12);
    set(gca,'FontSize',fs); grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(od,'weight_vs_offset.png'));

    % ---- Plot 5: tuning vs holdout per-seed
    ws = load(fullfile(od,'sweep_w21_print_1-20.mat'));  w = ws.T.err_final_m;
    hs = load(fullfile(od,'sweep_w21_print_21-40.mat')); h = hs.T.err_final_m;
    fh = figure('Visible','off','Color','w','Position',[100 100 640 420]);
    plot(ws.T.seed, w, 'b-o', 'LineWidth',1.2); hold on;
    plot(hs.T.seed, h, 'g-^', 'LineWidth',1.2);
    xlabel('seed'); ylabel('final |estimate - cube| (m)');
    legend('tuning seeds 1-20','holdout seeds 21-40','Location','northwest');
    title(sprintf('Tuning vs holdout (median %.2f vs %.2f cm)', ...
        median(w)*100, median(h)*100), 'FontSize', 12);
    set(gca,'FontSize',fs); grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(od,'tuning_vs_holdout.png'));

    fprintf('wrote: oscillation_before_after.png, error_dist_by_config.png,\n');
    fprintf('       weight_vs_offset.png, tuning_vs_holdout.png (pitch_gain_fit.png already done)\n');
end
