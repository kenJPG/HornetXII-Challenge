function apply_mods(force)
%APPLY_MODS  Apply the Camera + Mission blocks to HornetXII_Challenge.slx.
%
%   Idempotent and reproducible: running it against a clean clone rebuilds
%   the two-block wiring; running it again is a no-op unless force=true.
%
%   apply_mods          apply if missing, then save
%   apply_mods(true)    force re-apply (delete + rebuild) and save
%
%   The wiring here is the single source of truth for the model change --
%   sim/run_simscape_seed.m and notes/model_edits.md both follow it.  See
%   the worklog "Simulink integration (Step 7)" section for the rationale.
    if nargin < 1, force = false; end
    root = fileparts(fileparts(mfilename('fullpath')));   % bottom-camera-search
    addpath(root); addpath(fullfile(root,'lib'));
    addpath(fullfile(root,'src')); addpath(fullfile(root,'sim'));
    mdl = 'HornetXII_Challenge';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    open_system(fullfile(root, [mdl '.slx']));

    has_cam = ~isempty(find_system(mdl,'SearchDepth',1,'Name','Camera'));
    has_mis = ~isempty(find_system(mdl,'SearchDepth',1,'Name','Mission'));
    if has_cam && has_mis && ~force
        fprintf('apply_mods: Camera + Mission already present; nothing to do.\n');
        close_system(mdl, 0);
        return;
    end

    build_blocks(mdl);
    save_system(mdl);
    fprintf('apply_mods: applied and saved %s\n', fullfile(root,[mdl '.slx']));
    fprintf('  Camera  SampleTime=%s OutputDimensions=%s  fcn=%s\n', ...
        get_param([mdl '/Camera'],'SampleTime'), get_param([mdl '/Camera'],'OutputDimensions'), ...
        get_param([mdl '/Camera'],'MATLABFcn'));
    fprintf('  Mission SampleTime=%s OutputDimensions=%s  fcn=%s\n', ...
        get_param([mdl '/Mission'],'SampleTime'), get_param([mdl '/Mission'],'OutputDimensions'), ...
        get_param([mdl '/Mission'],'MATLABFcn'));
    close_system(mdl, 0);
end

function build_blocks(mdl)
    for b = {'EtaToVec','PosSel','DotToVec','VelSel','CamMux','Camera', ...
             'MisMux','Mission','MisDemux','delaySt'}
        if ~isempty(find_system(mdl,'SearchDepth',1,'Name',b{1}))
            delete_block([mdl '/' b{1}]);
        end
    end
    lh = get_param([mdl '/Constant1'],'LineHandles');
    if ~isempty(lh.Outport)
        delete_line(lh.Outport);       % Constant1 stays in place, disconnected
    end

    % ---- Camera chain: mux([eta->xyz (3), eta Q (4)]) -> 7
    add_block('built-in/BusToVector', [mdl '/EtaToVec']);
    add_block('simulink/Signal Routing/Demux', [mdl '/PosSel'], 'Outputs', '[3 3]');
    add_block('simulink/Signal Routing/Mux', [mdl '/CamMux'], 'Inputs', '2');
    add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [mdl '/Camera'], ...
        'MATLABFcn', 'sim_camera_step(u(1:3), u(4:7))', ...
        'OutputDimensions', '4', 'SampleTime', '0.1');

    % ---- velocity chain for the Mission block
    add_block('built-in/BusToVector', [mdl '/DotToVec']);
    add_block('simulink/Signal Routing/Demux', [mdl '/VelSel'], 'Outputs', '[3 3]');

    % ---- Mission chain: mux([pos 3, quat 4, vel 3, det 4, state 58]) -> 42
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
