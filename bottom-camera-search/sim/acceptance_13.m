function out = acceptance_13()
%ACCEPTANCE_13  Part 1.3 acceptance test: the new harness MUST oscillate.
%   Runs seed 2 pre-freeze (P.freeze_nbk = inf, EMA live) in the new pitch
%   harness and in the old level harness, and reports the |pos - tgt|
%   oscillation during SERVO.  Compares against the +/-0.855 m measured in
%   Simscape before the freeze fix.
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'lib')); addpath(fullfile(root,'src')); addpath(fullfile(root,'sim'));
    outdir = fullfile(root,'out','experiments');
    if ~exist(outdir,'dir'), mkdir(outdir); end

    % eul_to_quat must match quatern.m: quatern(eul_to_quat(r,p,0)) = Rz*Ry*Rx
    ok = true;
    for rp = [1 0; 0 1; 0.3 0.5; -0.2 0.4]
        q = eul_to_quat(rp(1), rp(2), 0);
        [~, R] = quatern(q);
        r = rp(1); p = rp(2);
        Rx = [1 0 0; 0 cos(r) -sin(r); 0 sin(r) cos(r)];
        Ry = [cos(p) 0 sin(p); 0 1 0; -sin(p) 0 cos(p)];
        Rref = Ry*Rx;
        if norm(R - Rref) > 1e-9, ok = false; end
    end
    fprintf('eul_to_quat <-> quatern consistency: %s\n', string(ok));

    [~, o1] = offline_sim(2, 300, struct('freeze_nbk', inf));                    % new pitch
    [~, o2] = offline_sim(2, 300, struct('freeze_nbk', inf, 'legacy', true));    % old level
    tr1 = o1{1}.tr; tr2 = o2{1}.tr;
    save(fullfile(outdir,'tr_prefreeze_new.mat'),    'tr1');
    save(fullfile(outdir,'tr_prefreeze_legacy.mat'), 'tr2');

    % tr cols: [t pos(3) tgt(3) vel(3) quat(4) mode]
    e1 = tr1(:,2:3) - tr1(:,5:6); ee1 = vecnorm(e1, 2, 2);   % |pos-tgt| horiz
    e2 = tr2(:,2:3) - tr2(:,5:6); ee2 = vecnorm(e2, 2, 2);
    m1 = tr1(:,15); m2 = tr2(:,15);
    for tag = {1 2}
        if tag{1}==1, ee=ee1; mm=m1; tt=tr1(:,1); nm='new pitch harness';
        else,         ee=ee2; mm=m2; tt=tr2(:,1); nm='old level harness'; end
        sv = find(mm==2,1,'first');
        if isempty(sv)
            fprintf('%s: never reached SERVO (mode trace [%s])\n', nm, ...
                strjoin(string(unique(mm)), ','));
            continue
        end
        ix = mm==2;
        amp = (max(ee(ix)) - min(ee(ix)))/2;
        fprintf('%s: SERVO t=%6.1f..%6.1f s |pos-tgt| max=%.3f min=%.3f amp=(max-min)/2=%.3f rms=%.3f m\n', ...
            nm, tt(sv), tt(find(mm==2,1,'last')), max(ee(ix)), min(ee(ix)), amp, rms(ee(ix)));
    end
    fprintf('Simscape pre-freeze reference: ring amplitude +/-0.855 m (documented, Failure 1)\n');
    out.tr1 = tr1; out.tr2 = tr2; out.ee1 = ee1; out.ee2 = ee2;
end
