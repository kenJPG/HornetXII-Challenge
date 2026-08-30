function y = mission_slx(u)
%MISSION_SLX  Simulink entry point for the mission (Interpreted MATLAB Fcn).
%
%   Packs everything the mission needs into one vector so a single
%   Interpreted MATLAB Fcn block can drive it:
%
%     u  = [pos(3); quat(4); vel(3); det(4); st(N)]             (14+N x 1)
%     y  = [setpoint(7); st(N)]                                 (7+N  x 1)
%
%   The 7-element setpoint replaces Constant1; the N-element state vector
%   (N = 68) feeds a Unit Delay (initial zeros) back into the block.
%
%   Logs one row per tick to mlog channel 'm':
%     [t, pos(3), vel(3), quat(4), det.valid, det.u, det.v, tgt(3), sp(3), mode]
    pos  = u(1:3);
    quat = u(4:7);
    vel  = u(8:10);
    det  = u(11:14);
    stv  = u(15:end);
    [sp, st_out] = mission_block(pos, quat, vel, det, stv);

    persistent tick
    if isempty(tick), tick = 0; end
    tick = tick + 1;
    t = (tick-1)*0.1;                    % Mission block sample time is 0.1 s
    st.mode = st_out(1);
    tg = st_out(6:8); tg(tg == -9999) = NaN; st.tgt = tg;
    mlog('add', 'm', t, [pos(:); vel(:); quat(:); det(1); det(2:3); ...
                         st.tgt(:); sp(1:3); st.mode]);
    y = [sp(:); st_out(:)];
end
