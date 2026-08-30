function det = detect_red_blob(img)
%DETECT_RED_BLOB  Find the red cube in an HxWx3 image.
%
%   Returns det with fields valid, u, v (pixel centroid, 1-indexed) and
%   area_px.  Starts as a global ratio-mask centroid; upgraded to the
%   largest connected component only if a two-red-region failure shows up
%   in practice (see worklog).
    I = double(img);
    R = I(:,:,1); G = I(:,:,2); B = I(:,:,3);
    mask = (R > 80) & (R > 1.6*G) & (R > 1.6*B);   % ratio test, illumination-robust
    det = struct('valid',false,'u',NaN,'v',NaN,'area_px',0);
    if sum(mask(:)) < 20, return; end               % reject specks
    [rows, cols] = find(mask);
    det.valid = true;
    det.u = mean(cols); det.v = mean(rows); det.area_px = numel(rows);
end
