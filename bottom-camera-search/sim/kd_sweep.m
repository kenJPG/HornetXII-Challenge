function kd_sweep()
%KD_SWEEP  Find kd that sustains the pre-freeze ring yet keeps the sweep.
%   For each kd, run seed 2 pre-freeze (ring) and seed 1 post-freeze (does
%   the sweep still cover the box / latch?).
    addpath('lib','src','sim');
    for kd = [1.05 1.2 1.5 2.0]
        P = struct('kd', kd);
        [~, o1] = offline_sim(2, 300, struct('kd', kd, 'freeze_nbk', inf));
        tr = o1{1}.tr; t = tr(:,1); pos = tr(:,2:4); tgt = tr(:,5:7); mode = tr(:,15);
        e = vecnorm(pos(:,1:2)-tgt(:,1:2),2,2);
        ix = mode==2;
        if any(ix)
            fprintf('kd=%.2f  seed2 prefrz: SERVO %s latched=%d  e max=%.3f amp=%.3f rms=%.3f\n', ...
                kd, mat2str([t(find(ix,1)) t(find(ix,1,'last'))]), ...
                any(mode==3), max(e(ix)), (max(e(ix))-min(e(ix)))/2, rms(e(ix)));
        else
            fprintf('kd=%.2f  seed2 prefrz: no SERVO (mode [%s])\n', kd, ...
                strjoin(string(unique(mode)), ','));
        end
        [~, o2] = offline_sim(1, 600, struct('kd', kd));
        fprintf('kd=%.2f  seed1 postfrz: latched=%d err=%.3f t_first=%.1f\n', ...
            kd, o2{1}.latched, o2{1}.err_final, o2{1}.t_first);
    end
end
