function make_config_compare()
%MAKE_CONFIG_COMPARE  Boxplot comparison of the configs under the
%   deterministic print renderer.  Hand-rolled (no Statistics toolbox):
%   box = q1..q3, line = median, whiskers = min..max, dots = per-seed.
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'sim'));
    od = fullfile(root,'out','experiments');
    if ~exist(od,'dir'), mkdir(od); end

    L = load(fullfile(od,'sweep_old_print_1-20.mat'));   o = L.T.err_final_m;
    G = load(fullfile(od,'sweep_shipped_1-20.mat'));     g = G.T.err_final_m;
    W = load(fullfile(od,'sweep_w21_print_1-20.mat'));   w = W.T.err_final_m;
    Gh = load(fullfile(od,'sweep_gate_print_21-40.mat')); gh = Gh.T.err_final_m;
    Wh = load(fullfile(od,'sweep_w21_print_21-40.mat')); wh = Wh.T.err_final_m;
    cfg = {o g w gh wh};
    name = {'old harness + gate\nseeds 1-20','pitch + gate (SHIPPED)\nseeds 1-20', ...
            'pitch + cos^2 weighting\nseeds 1-20','pitch + gate\nseeds 21-40 (holdout)', ...
            'pitch + cos^2 weighting\nseeds 21-40 (holdout)'};

    fh = figure('Visible','off','Color','w','Position',[80 80 760 460]);
    hold on;
    for i = 1:numel(cfg)
        x = i; d = sort(cfg{i}); n = numel(d);
        q = quantile(d, [0.25 0.5 0.75]);
        jit = (0:n-1)/(n-1) - 0.5;
        plot(x + 0.30*jit, d, 'k.', 'MarkerSize', 6);
        plot([x-0.22 x+0.22], [q(1) q(1)], 'b-', 'LineWidth', 1.8);   % q1
        plot([x-0.22 x+0.22], [q(3) q(3)], 'b-', 'LineWidth', 1.8);   % q3
        plot([x x], [q(1) q(3)], 'b-', 'LineWidth', 1.8);             % box sides
        plot([x-0.22 x+0.22], [q(2) q(2)], 'r-', 'LineWidth', 2.6);   % median
        plot([x x], [min(d) q(1)], 'k:', 'LineWidth', 1);             % whiskers
        plot([x x], [q(3) max(d)], 'k:', 'LineWidth', 1);
        text(x, max(d)+0.004, sprintf('max %.1f cm', max(d)*100), ...
            'HorizontalAlignment','center','FontSize',9);
        text(x, min(d)-0.006, sprintf('med %.1f cm', median(d)*100), ...
            'HorizontalAlignment','center','FontSize',9);
    end
    set(gca,'XTick',1:numel(cfg),'XTickLabel',name,'FontSize',9);
    xlim([0.4 numel(cfg)+0.6]);
    ylabel('final |estimate - cube| (m)');
    title('Config comparison under the deterministic print renderer', 'FontSize', 12);
    grid on;
    force_light_axes(fh);
    saveas(fh, fullfile(od,'config_compare.png'));

    fprintf('shipped gate 1-20:  med %.2f  max %.2f cm | old harness med %.2f max %.2f cm\n', ...
        median(g)*100, max(g)*100, median(o)*100, max(o)*100);
    fprintf('cos^2 1-20:         med %.2f  max %.2f cm | gate holdout med %.2f max %.2f | cos^2 holdout med %.2f max %.2f\n', ...
        median(w)*100, max(w)*100, median(gh)*100, max(gh)*100, median(wh)*100, max(wh)*100);
    fprintf('wrote out/experiments/config_compare.png\n');
end
