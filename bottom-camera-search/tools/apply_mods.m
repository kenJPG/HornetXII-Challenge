function apply_mods(force)
%APPLY_MODS  Apply (or update) the Camera + Mission blocks in
%            HornetXII_Challenge.slx.
%
%   Idempotent and reproducible: running it against a clean clone builds the
%   two-block wiring; running it against an already-modified model updates
%   the block parameters in place and adds any missing lines.  force has no
%   effect (the ensure semantics are already idempotent); kept for backward
%   compatibility.
%
%   apply_mods          build if missing, then save
%   apply_mods(true)    same (in-place update)
%
%   The wiring here is the single source of truth for the model change --
%   sim/run_simscape_seed.m and notes/model_edits.md both follow it.  See
%   the worklog "Simulink integration (Step 7)" section for the rationale.
%   The Mission state vector is 68 wide (see sim/mission_block.m).
    if nargin < 1, force = false; end
    root = fileparts(fileparts(mfilename('fullpath')));   % bottom-camera-search
    addpath(root); addpath(fullfile(root,'lib'));
    addpath(fullfile(root,'src')); addpath(fullfile(root,'sim'));
    mdl = 'HornetXII_Challenge';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    open_system(fullfile(root, [mdl '.slx']));

    build_mission_blocks(mdl);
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
