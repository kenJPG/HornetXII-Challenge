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
    build_blocks(mdl);
    mlog('reset');
    out = sim(mdl, 'StopTime', num2str(T_max));
    mlog('write', outfile);
    m = mlog('get','m');
    fprintf('seed %d: StopEvent=%s, ticks=%d, mode trace=[%s]\n', seed, ...
            out.SimulationMetadata.ExecutionInfo.StopEvent, size(m,1), ...
            strjoin(string(unique(m(:,end))), ', '));
    close_system(mdl, 0);
end

function build_blocks(mdl)
    for b = {'EtaToVec','PosSel','DotToVec','VelSel','CamMux','Camera', ...
             'MisMux','Mission','MisDemux','delaySt'}
        p = [mdl '/' b{1}];
        if ~isempty(find_system(mdl,'SearchDepth',1,'Name',b{1}))
            delete_block(p);
        end
    end
    lh = get_param([mdl '/Constant1'],'LineHandles');
    delete_line(lh.Outport);

    add_block('built-in/BusToVector', [mdl '/EtaToVec']);
    add_block('simulink/Signal Routing/Demux', [mdl '/PosSel'], 'Outputs', '[3 3]');
    add_block('simulink/Signal Routing/Mux', [mdl '/CamMux'], 'Inputs', '2');
    add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [mdl '/Camera'], ...
        'MATLABFcn', 'sim_camera_step(u(1:3), u(4:7))', ...
        'OutputDimensions', '4', 'SampleTime', '0.1');
    add_block('built-in/BusToVector', [mdl '/DotToVec']);
    add_block('simulink/Signal Routing/Demux', [mdl '/VelSel'], 'Outputs', '[3 3]');
    add_block('simulink/Signal Routing/Mux', [mdl '/MisMux'], 'Inputs', '5');
    add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [mdl '/Mission'], ...
        'MATLABFcn', 'mission_slx(u)', 'OutputDimensions', '65', 'SampleTime', '0.1');
    add_block('simulink/Signal Routing/Demux', [mdl '/MisDemux'], 'Outputs', '[7 58]');
    add_block('simulink/Discrete/Unit Delay', [mdl '/delaySt'], ...
        'SampleTime', '0.1', 'InitialCondition', 'zeros(1,58)');

    add_line(mdl, 'Simulator/3', 'EtaToVec/1');
    add_line(mdl, 'EtaToVec/1', 'PosSel/1');
    add_line(mdl, 'Simulator/4', 'DotToVec/1');
    add_line(mdl, 'DotToVec/1', 'VelSel/1');
    add_line(mdl, 'PosSel/1', 'CamMux/1');
    add_line(mdl, 'Simulator/2', 'CamMux/2');
    add_line(mdl, 'CamMux/1', 'Camera/1');
    add_line(mdl, 'PosSel/1', 'MisMux/1');
    add_line(mdl, 'Simulator/2', 'MisMux/2');
    add_line(mdl, 'VelSel/1', 'MisMux/3');
    add_line(mdl, 'Camera/1', 'MisMux/4');
    add_line(mdl, 'delaySt/1', 'MisMux/5');
    add_line(mdl, 'MisMux/1', 'Mission/1');
    add_line(mdl, 'Mission/1', 'MisDemux/1');
    add_line(mdl, 'MisDemux/1', 'Controller/1');
    add_line(mdl, 'MisDemux/2', 'delaySt/1');
end
