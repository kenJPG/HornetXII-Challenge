function out = run_simscape_seed(seed, T_max, outfile)
%RUN_SIMSCAPE_SEED  Run one Simscape mission with the camera + mission
%                   blocks wired in, and dump the mlog trace.
%
%   run_simscape_seed(seed)             300 s, out/run_seed<seed>.mat
%   run_simscape_seed(seed, T_max)      custom horizon
%   run_simscape_seed(seed, T_max, f)   custom output file
%
%   The two blocks (Camera, Mission) and their wiring are built
%   programmatically in a scratch copy of the model -- identical to the
%   manual edits described in notes/worklog.md -- so the .slx file on disk
%   is never touched.  Returns the sim output and writes the mlog 'm'
%   channel to outfile for offline diagnosis/plots.
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(root); addpath(fullfile(root,'lib'));
    addpath(fullfile(root,'src')); addpath(fullfile(root,'sim'));
    if nargin < 2 || isempty(T_max), T_max = 300; end
    if nargin < 3 || isempty(outfile)
        outfile = fullfile(root,'out', sprintf('run_seed%d.mat', seed));
    end
    if ~exist(fullfile(root,'out'),'dir'), mkdir(fullfile(root,'out')); end

    evalin('base', sprintf('Environment.target.seed = %d;', seed));
    evalin('base', 'VehicleParameters');
    mdl = 'HornetXII_Challenge';
    open_system(mdl);
    build_mission_blocks(mdl);
    mlog('reset');
    out = sim(mdl, 'StopTime', num2str(T_max));
    mlog('write', outfile);
    m = mlog('get','m');
    fprintf('seed %d: StopEvent=%s, ticks=%d, mode trace=[%s]\n', seed, ...
            out.SimulationMetadata.ExecutionInfo.StopEvent, size(m,1), ...
            strjoin(string(unique(m(:,end))), ', '));
    close_system(mdl, 0);
end
