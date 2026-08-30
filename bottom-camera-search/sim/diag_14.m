function diag_14()
%DIAG_14  Why does the new harness fail to detect/latch?
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'sim'));
    for s = [1 2 5]
        [~, outs] = offline_sim(s, 600, struct());
        o = outs{1};
        tr = o.tr;
        t = tr(:,1); pos = tr(:,2:4); tgt = tr(:,5:7); mode = tr(:,15);
        fprintf('seed %d: mode trace [%s]\n', s, strjoin(string(unique(mode)), ','));
        % mode transitions
        chg = [1; find(diff(mode)~=0)+1];
        for c = 1:numel(chg)
            i0 = chg(c);
            i1 = chg(min(c+1,numel(chg)));
            if i1 == i0, i1 = numel(t); else, i1 = i1 - 1; end
            fprintf('   t=%6.1f-%6.1f mode=%d pos=(%6.2f,%6.2f,%4.2f)\n', ...
                t(i0), t(i1), mode(i0), pos(i0,1), pos(i0,2), pos(i0,3));
        end
        Environment.target.seed = s; VehicleParameters;
        cube = [Environment.target.pos(1:2)];
        % min horizontal distance from cube ever reached
        dc = vecnorm(pos(:,1:2) - cube.', 2, 2);
        fprintf('   cube=(%.2f,%.2f) min dist=%.2f m at t=%.1f\n', ...
            cube(1), cube(2), min(dc), t(find(dc==min(dc),1)));
        % how far does pos wander off the sweep box?
        fprintf('   pos range x=[%.1f %.1f] y=[%.1f %.1f]\n', ...
            min(pos(:,1)), max(pos(:,1)), min(pos(:,2)), max(pos(:,2)));
    end
end
