function check_committed(seed, outfile)
%CHECK_COMMITTED  Run the committed HornetXII_Challenge.slx end to end.
%   Exercises the Camera + Mission blocks as saved in the model and reports
%   the mission outcome.  check_committed(2) is the regression check; any
%   seed works.
%
%   check_committed              seed 2, 300 s, out/run_seed2_committed.mat
%   check_committed(seed)        custom seed
%   check_committed(seed, file)  custom output file
    addpath('lib','src','sim');
    root = fileparts(fileparts(mfilename('fullpath')));
    if nargin < 1 || isempty(seed), seed = 2; end
    if nargin < 2 || isempty(outfile)
        outfile = fullfile(root,'out', sprintf('run_seed%d_committed.mat', seed));
    end
    evalin('base', sprintf('Environment.target.seed = %d;', seed));
    evalin('base','VehicleParameters');
    mlog('reset');
    open_system(fullfile(root,'HornetXII_Challenge.slx'));
    out = sim('HornetXII_Challenge', 'StopTime', '300');
    m = mlog('get','m');
    fprintf('StopEvent: %s\n', out.SimulationMetadata.ExecutionInfo.StopEvent);
    fprintf('mlog: %d rows x %d cols, mode trace [%s]\n', size(m,1), size(m,2), ...
        strjoin(string(unique(m(:,end))), ','));
    close_system('HornetXII_Challenge', 0);

    % mlog layout: [t pos(3) vel(3) quat(4) valid u v tgt(3) sp(3) mode]
    t = m(:,1); pos = m(:,2:4); valid = m(:,12); tgt = m(:,15:17); mode = m(:,21);
    cube = evalin('base','Environment.target.xy(:)');
    f = find(valid==1,1,'first');
    h = find(mode==3,1,'first');
    fprintf('cube xy: %.2f %.2f\n', cube(1), cube(2));
    fprintf('first detection t=%.1f s\n', t(f));
    fprintf('HOLD latched t=%.1f s\n', t(h));
    fprintf('  pos@latch = (%.3f %.3f %.3f)\n', pos(h,1), pos(h,2), pos(h,3));
    fprintf('  tgt@latch = (%.3f %.3f)\n', tgt(h,1), tgt(h,2));
    fprintf('  |pos-cube| = %.3f m, |tgt-cube| = %.3f m, speed = %.3f m/s\n', ...
        norm(pos(h,1:2)-cube.'), norm(tgt(h,1:2)-cube.'), norm(m(h,5:6)));
    % save this trace for comparison (do not clobber the deliverable file)
    S = struct('m', m); save(outfile, 'S');
end
