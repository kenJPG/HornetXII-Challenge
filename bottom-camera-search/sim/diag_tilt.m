function diag_tilt()
%DIAG_TILT  Why is the tilt-vs-accel fit flat?  Inspect the time series,
%   separate pitch/roll and the body-z (camera-boresight) tilt from the
%   total rotation (which includes yaw), and try lagged correlation.
    root = fileparts(fileparts(mfilename('fullpath')));
    m = [];
    for s = [2 19]
        d = load(fullfile(root,'out', sprintf('run_seed%d_committed.mat', s)));
        m = [m; d.S.m];
    end
    t = m(:,1); vel = m(:,5:7); quat = m(:,8:11); mode = m(:,21);
    w = quat(:,1); e1=quat(:,2); e2=quat(:,3); e3=quat(:,4);
    % R = Rz(yaw)*Ry(pitch)*Rx(roll), NED<-BODY (quatern convention)
    R31 = 2*(w.*e2 + e1.*e3);          % = -sin(pitch)
    R32 = 2*(w.*e3 - e1.*e2);          % = cos(pitch) sin(roll)
    R33 = 1 - 2*(e1.^2 + e2.^2);       % = cos(pitch) cos(roll)
    ztilt = acosd(min(abs(R33),1));    % body-z (camera bore) vs NED-z tilt
    pitch = asind(-R31);
    roll  = atan2d(R32, R33);

    ax = [0; diff(vel(:,1))]/0.1;      % NED x accel
    ay = [0; diff(vel(:,2))]/0.1;      % NED y accel
    a  = [0; diff(vecnorm(vel(:,1:2),2,2))]/0.1;
    sm = @(x) conv(x, ones(1,11)/11, 'same');     % ~1 s smoothing
    axs = sm(ax); ays = sm(ay); asm = sm(a);

    p = @(x,y) (sum((x-mean(x)).*(y-mean(y))))/sqrt(sum((x-mean(x)).^2)*sum((y-mean(y)).^2));
    fprintf('total rotation tilt: max %.2f, rms %.2f deg (includes yaw)\n', ...
        max(2*acosd(min(abs(w),1))), rms(2*acosd(min(abs(w),1))));
    fprintf('camera z-tilt:        max %.2f, rms %.2f deg\n', max(ztilt), rms(ztilt));
    fprintf('pitch: max %.2f rms %.2f | roll: max %.2f rms %.2f deg\n', ...
        max(abs(pitch)), rms(pitch), max(abs(roll)), rms(roll));

    fprintf('corr(ztilt, |a|)        = %.3f\n', p(ztilt, abs(a)));
    fprintf('corr(ztilt, |a|smoothed)= %.3f\n', p(ztilt, abs(asm)));
    fprintf('corr(pitch, a_x sm)     = %.3f\n', p(pitch, axs));
    fprintf('corr(roll,  a_y sm)     = %.3f\n', p(roll, ays));
    % lag search on smoothed accel vs ztilt
    best = [0 -1];
    for k = -30:30
        if k >= 0
            r = p(ztilt(1+k:end), abs(asm(1:end-k)));
        else
            r = p(ztilt(1:end+k), abs(asm(1-k:end)));
        end
        if ~isnan(r) && abs(r) > abs(best(2)), best = [k r]; end
    end
    fprintf('best lag = %+d ticks, corr %.3f\n', best(1), best(2));
    % binned regression: mean ztilt per decile of smoothed |a|
    [~,ord] = sort(abs(asm));
    nb = 10; binmean = zeros(1,nb); binedge = zeros(1,nb+1);
    n = numel(asm);
    for b = 1:nb
        ix = ord(round((b-1)*n/nb)+1 : round(b*n/nb));
        binmean(b) = mean(ztilt(ix));
        binedge(b+1) = abs(asm(ix(end)));
    end
    fprintf('decile |a| bounds: %s\n', num2str(round(binedge*100)/100));
    fprintf('decile mean ztilt : %s deg\n', num2str(round(binmean*100)/100));

    % where does the camera tilt happen? phase statistics
    for mo = 1:3
        ix = mode == mo;
        fprintf('mode %d: n=%d, ztilt rms %.2f deg, |a| rms %.3f m/s^2\n', ...
            mo, sum(ix), rms(ztilt(ix)), rms(abs(a(ix))));
    end
    [~,ii] = sort(ztilt,'descend');
    for k = 1:6
        j = ii(k);
        fprintf('top tilt %2.1f deg at t=%6.1f mode=%d spd=%.2f m/s\n', ...
            ztilt(j), t(j), mode(j), vecnorm(vel(j,1:2)));
    end
end
