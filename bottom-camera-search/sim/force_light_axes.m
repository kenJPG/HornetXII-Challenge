function force_light_axes(fh)
%FORCE_LIGHT_AXES  Force a saved figure to render with light axes.
%
%   MATLAB's dark desktop theme leaks into saved PNGs even when the figure
%   Color is set to 'w' -- the axes background, ticks and grid stay dark.
%   Call force_light_axes(fh) immediately before saveas/print/exportgraphics
%   to force the figure theme (where supported) and white/grey axes colours.
%   Uses findall so subplots and any nested axes are covered, not just gca.
    if nargin < 1 || isempty(fh), fh = gcf; end
    fh.Color = 'w';
    if isprop(fh, 'Theme')
        fh.Theme = 'light';
    end
    axs = findall(fh, 'Type', 'axes');
    for i = 1:numel(axs)
        axs(i).Color = 'w';
        axs(i).XColor = [0.15 0.15 0.15];
        axs(i).YColor = [0.15 0.15 0.15];
        axs(i).GridColor = [0.5 0.5 0.5];
        axs(i).GridAlpha = 0.3;
    end
end
