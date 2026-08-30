function diag_determinism()
%DIAG_DETERMINISM  Run the same seed twice with print rendering and check
%   the frame-hash sequences and final error are identical.
    addpath('lib','src','sim');
    for s = [2 14]
        [~, o1] = offline_sim(s, 300, struct('record_hashes', true));
        [~, o2] = offline_sim(s, 300, struct('record_hashes', true));
        h1 = o1{1}.hashes; h2 = o2{1}.hashes;
        sameH = size(h1,1)==size(h2,1) && (size(h1,1)==0 || isequal(h1,h2));
        sameE = isequaln(o1{1}.err_final, o2{1}.err_final);
        fprintf('seed %d: nframes %d/%d  hashes identical=%d  err1=%.4f err2=%.4f  err same=%d\n', ...
            s, size(h1,1), size(h2,1), sameH, o1{1}.err_final, o2{1}.err_final, sameE);
    end
end
