function chkbg(f)
img = imread(f);
[h,w,~] = size(img);
% sample: corners, top/bottom edges, left/right edges, center
pts = {[1 1],[1 w],[h 1],[h w],[round(h/2) 1],[round(h/2) w],[1 round(w/2)],[h round(w/2)],[round(h/2) round(w/2)]};
fprintf('%s: %dx%d  ', f, w, h);
for k = 1:numel(pts)
    p = img(pts{k}(1), pts{k}(2), :);
    fprintf('[%d %d %d] ', p(1), p(2), p(3));
end
fprintf('\n');
end
