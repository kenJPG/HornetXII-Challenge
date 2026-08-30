function pg_kd_sweep()
%PG_KD_SWEEP  Find the smallest pitch_gain (closest to the measured 1.87)
%   that sustains a 0.3-0.8 m pre-freeze ring at kd ~1.1-1.2, while the
%   post-freeze sweep still latches.
    addpath('lib','src','sim');
    grid = [1.1 3.0; 1.1 4.0; 1.2 3.0; 1.2 4.0; 1.2 5.0];
    for k = 1:size(grid,1)
        kd = grid(k,1); pg = grid(k,2);
        P = struct('kd', kd, 'pitch_gain', deg2rad(pg));
        [~, o1] = offline_sim(2, 300, struct('kd', kd, 'pitch_gain', deg2rad(pg), 'freeze_nbk', inf));
        tr = o1{1}.tr; t = tr(:,1); pos = tr(:,2:4); tgt = tr(:,5:7); mode = tr(:,15);
        e = vecnorm(pos(:,1:2)-tgt(:,1:2),2,2); ix = mode==2;
        if any(ix)
            fprintf('kd=%.1f pg=%.1f  prefrz: latched=%d SERVO[%.0f %.0f] e max=%.3f amp=%.3f\n', ...
                kd, pg, any(mode==3), t(find(ix,1)), t(find(ix,1,'last')), max(e(ix)), (max(e(ix))-min(e(ix)))/2);
        else
            fprintf('kd=%.1f pg=%.1f  prefrz: no SERVO\n', kd, pg);
        end
        for s = [1 5]
            [~, o2] = offline_sim(s, 600, struct('kd', kd, 'pitch_gain', deg2rad(pg)));
            fprintf('kd=%.1f pg=%.1f  seed%d postfrz: latched=%d err=%.3f t_first=%.1f\n', ...
                kd, pg, s, o2{1}.latched, o2{1}.err_final, o2{1}.t_first);
        end
    end
end
