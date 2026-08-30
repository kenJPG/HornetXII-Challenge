function nav = harness_dyn(nav, vd, P)
%HARNESS_DYN  One tick of the offline vehicle model (plant + attitude).
%
%   nav is the vehicle struct (pos, quat, vel, vel_dot); vd the (clamped)
%   desired velocity from the mission setpoint controller; P the harness
%   parameters.  Returns nav integrated one dt.
%
%   New (default) behaviour -- matches the Simscape plant in the ways that
%   matter for estimation:
%     * attitude: the vehicle pitches/rolls with commanded acceleration
%       (pitch = -P.pitch_gain*a_cmd(1), roll = P.pitch_gain*a_cmd(2)),
%       so the camera boresight (body-z) tilts and the back-projection is
%       attitude-coupled.  This is a steady-state approximation with no
%       rotational dynamics: pitch responds instantly to commanded
%       acceleration, so it captures the coupling mechanism but
%       under-represents transient attitude overshoot.
%     * translation: the horizontal velocity responds to vd as a second-
%       order system (zeta ~ 0.25), i.e. an underdamped plant -- the audit
%       found lineardampingcoe = [0 0 0 0 0 0], so near hover the vehicle
%       rings.  Vertical stays first-order: the Simscape depth loop settles
%       cleanly and a ringing depth would fight the aligned() altitude gate.
%   legacy=true reproduces the old level point mass (identity quaternion,
%   first-order lag) for before/after comparison plots.
    dt = P.dt;
    if isfield(P,'legacy') && P.legacy
        nav.vel = nav.vel + (vd - nav.vel)*(dt/P.tau);
        nav.quat = [1 0 0 0];
        nav.pos = nav.pos + nav.vel*dt;
        return
    end
    a_cmd = (vd - nav.vel)/P.tau;
    pitch = -P.pitch_gain*a_cmd(1);      % nose down when accelerating forward
    roll  =  P.pitch_gain*a_cmd(2);
    nav.quat = eul_to_quat(roll, pitch, 0);

    w2 = P.wn^2;
    nav.vel_dot(1:2) = nav.vel_dot(1:2) + ...
        (-2*P.zeta*P.wn*nav.vel_dot(1:2) - w2*(nav.vel(1:2)-vd(1:2)))*dt;
    nav.vel(1:2) = nav.vel(1:2) + nav.vel_dot(1:2)*dt;
    nav.vel(3) = nav.vel(3) + (vd(3)-nav.vel(3))*(dt/P.tau);
    nav.pos = nav.pos + nav.vel*dt;
end
