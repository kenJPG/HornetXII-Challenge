function diag_frames(seed)
%DIAG_FRAMES  Hash every rendered frame of one seed and count consecutive
%   duplicates -- evidence of stale getframe frames (an old image paired
%   with a current pose silently corrupts the back-projection).
    addpath('lib','src','sim');
    if nargin < 1, seed = 2; end
    [~, outs] = offline_sim(seed, 300, struct('record_hashes', true));
    o = outs{1};
    H = o.hashes;
    n = size(H,1);
    same = all(H(2:end,:) == H(1:end-1,:), 2);
    ndup = sum(same);
    % longest run of consecutive identical frames
    mx = 0; cur = 0;
    for i = 1:numel(same)
        if same(i), cur = cur + 1; mx = max(mx, cur);
        else, cur = 0; end
    end
    % runs of length >= 2
    runs = []; i = 1;
    while i <= numel(same)
        if same(i)
            j = i; while j <= numel(same) && same(j), j = j + 1; end
            runs(end+1) = j - i + 1; i = j;
        else, i = i + 1; end
    end
    fprintf('seed %d, getframe render: %d frames rendered\n', seed, n);
    fprintf('consecutive duplicate PAIRS: %d (%.1f%% of transitions)\n', ndup, 100*ndup/max(1,n-1));
    fprintf('longest run of identical frames: %d\n', mx);
    fprintf('any duplicate (non-unique) frames: %d (%.1f%%)\n', n - size(unique(H,'rows'),1), 100*(n-size(unique(H,'rows'),1))/max(1,n));
    if ~isempty(runs)
        fprintf('run lengths (>=2): %s\n', num2str(runs));
    end
end
