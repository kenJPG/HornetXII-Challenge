function [st, setpoint, status] = mission_step(st, nav, det, P)
%MISSION_STEP  Bottom-camera search mission: SWEEP -> SERVO -> HOLD.
%
%   st is the FSM state (persisted externally, e.g. by a Unit Delay in
%   Simulink).  nav is the vehicle state (.pos 3x1 NED, .quat 1x4 wxyz,
%   .vel 3x1 NED).  det is a detector struct (.valid, .u, .v).  P holds all
%   thresholds.  setpoint is a 7x1 [x y z qw qx qy qz]; status is 1=SWEEP
%   2=SERVO 3=HOLD.
%
%   SWEEP: fly a boustrophedon over the search box at search_z until the
%   cube is seen often enough.  SERVO: centre over the estimated target
%   position at settle_z until aligned.  HOLD: latch.
    if nargin < 4 || isempty(P), P = mission_defaults(); end
    if ~isfield(st,'mode')
        st.mode = 1; st.wp = 1; st.tgt = [NaN;NaN;NaN];
        st.hist = false(1,20); st.settle = 0;
        st.freeze = false; st.nbk = 0; st.buf = nan(3,10);
    end
    st.hist = [st.hist(2:end), det.valid];
    rate = mean(st.hist);

    if det.valid                                   % fold into target estimate
        % Nadir gate: only accept a back-projection when the blob is near
        % the image centre.  Off-nadir samples carry the top-face parallax
        % bias (the centroid sits half a cube-side above the floor plane
        % being intersected), which grows with viewing angle; near-nadir
        % samples do not (Step 4).
        if norm([det.u - P.K.cx, det.v - P.K.cy]) < 0.45*P.K.width
            [R_nc, t_n] = camera('pose', nav.pos, nav.quat, P.mount);
            [p, ok] = backproject_to_floor(det, R_nc, t_n, P.K, P.plane_z);
            if ok
                st.nbk = st.nbk + 1;
                st.buf = [st.buf(:,2:end), p];    % rolling last-10 window
                if ~st.freeze                     % frozen: don't move the estimate
                    if any(isnan(st.tgt)), st.tgt = p;
                    else, st.tgt = (1-P.ema)*st.tgt + P.ema*p; end
                end
            end
        end
    end

    switch st.mode
        case 1                                     % SWEEP
            wp = sweep_waypoint(st.wp, P);
            setpoint = level_sp([wp; P.search_z]);
            if norm(nav.pos(1:2)-wp) < P.wp_tol, st.wp = st.wp + 1; end
            if rate > 0.30 && ~any(isnan(st.tgt)), st.mode = 2; end
        case 2                                     % SERVO
            % Freeze the target estimate once the EMA has had >=10 good
            % (near-nadir) back-projections AND the vehicle is within
            % 0.2 m horizontally -- i.e. the estimate is near-overhead,
            % where the top-face bias is gone.  Locks in the MEAN of the
            % last 10 rather than the instantaneous value, preserving the
            % averaging.  Back-projection depends on attitude; a moving
            % estimate re-commands acceleration and rings an undamped
            % vehicle, an oscillation the offline harness (no attitude)
            % could not exhibit.
            if ~st.freeze && st.nbk >= 10 && norm(nav.pos(1:2)-st.tgt(1:2)) < 0.20
                st.tgt = mean(st.buf, 2, 'omitnan');
                st.freeze = true;
            end
            setpoint = level_sp([st.tgt(1:2); P.settle_z]);
            if aligned(nav, st, P)
                st.settle = st.settle + P.dt;
                if st.settle >= P.settle_hold, st.mode = 3; end
            else
                st.settle = 0;
                if rate < 0.10, st.mode = 1; ...   % lost it, resume sweep
                       st.freeze = false; st.nbk = 0; end
            end
        case 3                                     % HOLD (latched)
            setpoint = level_sp([st.tgt(1:2); P.settle_z]);
    end
    status = st.mode;
end

function tf = aligned(nav, st, P)
%THE definition of "found it and centred over it".  The challenge asks to
%make this precise; this is it:
%   15 of the last 20 frames valid, a finite target estimate, within 10 cm
%   of it horizontally, nearly stopped, and holding the settle altitude.
    tf = sum(st.hist(end-19:end)) >= 15 ...                    % 15 of last 20 frames
      && ~any(isnan(st.tgt)) ...
      && norm(nav.pos(1:2) - st.tgt(1:2)) < 0.10 ...           % within 10 cm
      && norm(nav.vel(1:2)) < 0.05 ...                         % nearly stopped
      && abs((P.floor_z - nav.pos(3)) - P.settle_alt) < 0.10;  % altitude held
end

function sp = level_sp(xyz), sp = [xyz(:); 1; 0; 0; 0]; end

function wp = sweep_waypoint(k, P)
%SWEEP_WAYPOINT  k-th corner of a boustrophedon over P.sweep_box.
%   Tracks run along x (north), stepping in y (east) by P.track_spacing.
%   Track spacing is < 0.7x the camera footprint (3 m swath at 1.5 m
%   altitude, 90 deg HFOV) so the floor is fully covered.
    xmin = P.sweep_box(1); xmax = P.sweep_box(2);
    ymin = P.sweep_box(3); ymax = P.sweep_box(4);
    n_line = floor((ymax - ymin)/P.track_spacing) + 1;
    li = min(floor((k-1)/2), n_line-1);          % track line index (0-based)
    y = min(ymin + li*P.track_spacing, ymax);
    if mod(li,2) == 0                            % even lines go +x
        x = xmin + (mod(k,2)==0)*(xmax-xmin);
    else                                         % odd lines go -x
        x = xmax - (mod(k,2)==0)*(xmax-xmin);
    end
    wp = [x; y];
end
