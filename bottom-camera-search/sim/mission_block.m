function [sp, st_out] = mission_block(pos, quat, vel, det, st_in)
%MISSION_BLOCK  Codegen/block-friendly wrapper around mission_step.
%
%   Packs/unpacks the FSM state st to/from a 26-vector so it can ride a
%   Unit Delay (visible and loggable), and adapts the numeric block inputs
%   into the nav/det structs mission_step expects.  Used by mission_slx and
%   the Simulink Mission block.  Works interpreted and (mostly) codegen.
%
%   st vector layout (68): [mode wp settle freeze nbk tgt(3) buf(30)
%                           wbuf(10) hist(20)].
    persistent P
    if isempty(P)
        P = mission_defaults();
    end
    st = unpack_st(st_in);
    nav = struct('pos', pos(:), 'quat', quat(:).', 'vel', vel(:));
    detS = struct('valid', det(1) > 0.5, 'u', det(2), 'v', det(3), ...
                  'area_px', det(4));
    [st, sp, ~] = mission_step(st, nav, detS, P);
    st_out = pack_st(st);
    sp = sp(:);
end

function v = pack_st(st)
    t = st.tgt(:).'; t(isnan(t)) = -9999;   % sentinel: uninitialised target
    b = st.buf(:).'; b(isnan(b)) = -9999;   % sentinel: unfilled buffer slots
    b = [b, -9999*ones(1, 30-numel(b))];    % pad to 30
    w = st.wbuf; w(isnan(w)) = -9999;
    w = [w, -9999*ones(1, 10-numel(w))];    % pad to 10
    v = double([st.mode, st.wp, st.settle, st.freeze, st.nbk, t, b, w, st.hist]);
end

function st = unpack_st(v)
    if isempty(v) || (numel(v) >= 68 && all(v == 0))
        st = struct();               % first call: let mission_step initialise
    else
        st.mode   = v(1);
        st.wp     = v(2);
        st.settle = v(3);
        st.freeze = logical(v(4));
        st.nbk    = v(5);
        t = v(6:8); t(t == -9999) = NaN;
        st.tgt    = t(:);
        b = v(9:38); b(b == -9999) = NaN;
        st.buf    = reshape(b, 3, []);
        w = v(39:48); w(w == -9999) = NaN;
        st.wbuf   = w(:).';
        st.hist   = reshape(v(49:68), 1, []);   % row, as mission_step expects
    end
end
