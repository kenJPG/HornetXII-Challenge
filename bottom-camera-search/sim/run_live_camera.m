function out = run_live_camera(seed, T_max)
%RUN_LIVE_CAMERA  Run a Simscape mission with the live bottom-camera view.
%
%   Opens the committed HornetXII_Challenge model (shipped gate config),
%   runs it with the camera block pushing every rendered frame to a visible
%   figure, and returns after the sim finishes -- for screen recording.
%
%   run_live_camera             seed 2, 90 s
%   run_live_camera(seed, T)    custom seed / horizon
%
%   The window stays open at the end; close it manually.  Slow: the Simscape
%   plant runs ~2 s wall per simulated second (the print renderer adds a
%   bit), so a 90 s mission is ~4-5 min of wall time.
    global CAMERA_LIVE
    addpath('lib','src','sim');
    if nargin < 1 || isempty(seed), seed = 2; end
    if nargin < 2 || isempty(T_max), T_max = 90; end

    CAMERA_LIVE = true;
    evalin('base', sprintf('Environment.target.seed = %d;', seed));
    evalin('base', 'VehicleParameters');
    open_system('HornetXII_Challenge.slx');
    build_mission_blocks('HornetXII_Challenge');
    mlog('reset');
    out = sim('HornetXII_Challenge', 'StopTime', num2str(T_max));
    CAMERA_LIVE = false;
    m = mlog('get','m');
    fprintf('seed %d: StopEvent=%s, mode trace=[%s], %d ticks\n', seed, ...
        out.SimulationMetadata.ExecutionInfo.StopEvent, ...
        strjoin(string(unique(m(:,end))), ', '), size(m,1));
    close_system('HornetXII_Challenge', 0);
end
