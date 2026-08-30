function fit_pitch_clean()
%FIT_PITCH_CLEAN  Pitch-gain fit on the physically relevant data only.
%   The global fit is swamped by HOLD (all zeros) and the initial dive.
%   Fit  pitch = -gain*a_x  on SWEEP+SERVO phases after the dive transient.
    root = fileparts(fileparts(mfilename('fullpath')));
    m = [];
    for s = [2 19]
        d = load(fullfile(root,'out', sprintf('run_seed%d_committed.mat', s)));
        m = [m; d.S.m];
    end
    t = m(:,1); vel = m(:,5:7); quat = m(:,8:11); mode = m(:,21);
    w = quat(:,1); e1=quat(:,2); e2=quat(:,3); e3=quat(:,4);
    R31 = 2*(w.*e2 + e1.*e3);
    R32 = 2*(w.*e3 - e1.*e2);
    R33 = 1 - 2*(e1.^2 + e2.^2);
    pitch = asind(-R31); roll = atan2d(R32, R33);
    ax = [0; diff(vel(:,1))]/0.1;
    ay = [0; diff(vel(:,2))]/0.1;
    sm = @(x) conv(x, ones(1,11)/11, 'same');
    axs = sm(ax); ays = sm(ay);

    for tag = {'mode12 t>5', 'mode12 t>10', 'mode1 t>10', 'mode2', 'all'}
        switch tag{1}
            case 'mode12 t>5',  ix = (mode<=2) & t>5;
            case 'mode12 t>10', ix = (mode<=2) & t>10;
            case 'mode1 t>10',  ix = (mode==1) & t>10;
            case 'mode2',       ix = (mode==2);
            case 'all',         ix = true(size(mode));
        end
        n = sum(ix);
        c1 = -(pitch(ix)'*axs(ix))/(axs(ix)'*axs(ix));       % pitch = -c1*ax, LS
        c1i = polyfit(axs(ix), pitch(ix), 1);
        yh = -c1*axs(ix); ss_tot = sum((pitch(ix)-mean(pitch(ix))).^2);
        ss_res = sum((pitch(ix)-yh).^2); r2 = 1-ss_res/ss_tot;
        fprintf('%-10s n=%4d  gain(through0)=%5.2f deg/(m/s^2)  gain(interc)=%5.2f (int %.2f)  R^2=%.2f\n', ...
            tag{1}, n, c1, c1i(1), c1i(2), r2);
    end
    % also roll vs a_y (through 0)
    ix = (mode<=2) & t>5;
    c1 = (roll(ix)'*ays(ix))/(ays(ix)'*ays(ix));
    fprintf('roll vs a_y (mode12 t>5): gain %5.2f deg/(m/s^2)\n', c1);
end
