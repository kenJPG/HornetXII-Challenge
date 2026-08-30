function varargout = camera(action, varargin)
%CAMERA  Simulated bottom camera: intrinsics, pose, rendering.
%
%   camera('K')                       intrinsics struct (camera('K') from base)
%   [R_nc,t_n] = camera('pose', ...)  CAMERA->NED rotation + optical centre
%   img = camera('render', ...)       HxWx3 uint8 image
%   camera('calibrate')               one-off camva calibration (run once)
%   camera('reset')                   discard cached scene (forces rebuild)
    switch action
        case 'K',      [varargout{1:nargout}] = intrinsics(varargin{:});
        case 'pose',   [varargout{1:nargout}] = pose(varargin{:});
        case 'render', [varargout{1:nargout}] = render(varargin{:});
        case 'calibrate', [varargout{1:nargout}] = calibrate(varargin{:});
        case 'reset',  clear_render_scene();
    end
end

function K = intrinsics(hfov_deg, w, h)
    if nargin < 1 || isempty(hfov_deg), hfov_deg = 90; end
    if nargin < 2 || isempty(w), w = 320; end
    if nargin < 3 || isempty(h), h = 240; end
    K.width = w;  K.height = h;  K.hfov_deg = hfov_deg;
    K.fx = (w/2) / tan(deg2rad(hfov_deg)/2);
    K.fy = K.fx;                      % square pixels
    K.cx = (w+1)/2;  K.cy = (h+1)/2;  % MATLAB is 1-indexed
    % camva calibration (see worklog, Step 2):
    % MATLAB's camva is the VERTICAL view angle; with a 320x240 viewport the
    % horizontal half-angle is widened by the W/H aspect ratio, so the
    % focal length that a point sees is fx = (H/2)/tan(camva/2).  Setting
    % camva = 2*atan((H/2)/fx_design) therefore reproduces the design
    % fx = (W/2)/tan(hfov_deg/2) = 160 exactly.  Verified empirically: a
    % marker 0.6 m off boresight at 1.45 m range lands at du = 66.15 px
    % (design prediction fx*0.6/1.45 = 66.21) to within 0.1 px.
    K.camva = rad2deg(2*atan((h/2)/K.fx));
end

function [R_nc, t_n] = pose(pos_ned, q_wxyz, mount_body)
% R_nc rotates CAMERA -> NED.  t_n is the optical centre in NED.
% mount_body is in BODY frame; +z is DOWN, so [0;0;0.05] is 5 cm below origin.
    q = q_wxyz(:).';
    q = q / norm(q);                  % quatern() errors on non-unit input
    [~, R_nb] = quatern(q);           % NED <- BODY
    R_bc = [ 0 -1  0                  % x_cam = +y_body (starboard)
             1  0  0                  % y_cam = -x_body (aft)
             0  0  1 ];               % z_cam = +z_body (down)
    R_nc = R_nb * R_bc;
    t_n  = pos_ned(:) + R_nb * mount_body(:);
end

function img = render(R_nc, t_n, K, scene)
    persistent sc
    if isempty(sc) || ~isequal(sc.key, scene_key(scene))
        if isfield(sc,'f') && ishandle(sc.f), close(sc.f); end
        sc = build_scene(K, scene);
        sc.key = scene_key(scene);
        sc.warmed = false;
    end
    if ~sc.warmed                       % warm the renderer once
        campos(sc.ax, [0 0 -5]);
        camtarget(sc.ax, [0 0 0]);
        drawnow; print(sc.f, '-RGBImage');
        sc.warmed = true;
    end
    % NED z-down -> graphics z-up: negate the z component everywhere.
    cam = [t_n(1); t_n(2); -t_n(3)];
    dg  = R_nc*[0;0;1];
    dg  = [dg(1); dg(2); -dg(3)];
    tgt = cam + 3*dg/norm(dg);
    yc  = R_nc*[0;1;0];               % image-down in NED
    upg = -[yc(1); yc(2); -yc(3)];    % image-up in graphics
    campos(sc.ax, cam);
    camtarget(sc.ax, tgt);
    camup(sc.ax, upg);
    camva(sc.ax, K.camva);
    camproj(sc.ax, 'perspective');
    drawnow
    % print(fig,'-RGBImage') renders offscreen and deterministically;
    % getframe read the on-screen framebuffer and could return a stale
    % frame (diagnosed in the harness-fidelity review: same config gave
    % 19.4 cm then 25.7 cm across runs).  PaperPosition is set in
    % build_scene so -r100 returns exactly K.width x K.height -- print
    % otherwise uses the paper size (500x375 for a 320x240 figure) and
    % resampling distorts the projection by ~1.4 px.
    img = print(sc.f, '-RGBImage', '-r100');
    if size(img,1) ~= K.height || size(img,2) ~= K.width
        img = resize_nn(img, K.height, K.width);
    end
    if size(img,3) == 1, img = repmat(img,[1 1 3]); end
    % MATLAB's camera basis is horizontally mirrored relative to the NED
    % camera convention (x_cam = +east, y_cam = +south = image-down).
    % Empirically verified during camva calibration: with image-up = north
    % the vertical axis is correct and only u needs a left-right flip.
    img = fliplr(img);
    img = uint8(img);
end

function sc = build_scene(K, scene)
    f = figure('Visible','off','Color','k','Units','pixels', ...
               'Position',[0 0 K.width K.height]);
    % print(-r100) renders this paper region at K.width x K.height exactly.
    % The axes must be NORMALIZED [0 0 1 1] (not pixel-sized): with a
    % pixel-sized axes, the OS title-bar strip shifts the axes' paper
    % footprint to a wider aspect than the viewport, widening the
    % horizontal FOV by ~2.3 px (measured during the print switch).
    set(f,'PaperUnits','inches', 'PaperPosition',[0 0 K.width/100 K.height/100]);
    ax = axes(f,'Units','normalized','Position',[0 0 1 1], ...
              'Color','k','XTick',[],'YTick',[],'ZTick',[]);
    hold(ax,'on'); axis(ax,'vis3d'); daspect(ax,[1 1 1]);
    set(ax,'Clipping','off');

    % ---- seafloor: 10x10 checkerboard of tile_side squares at z = floor_z.
    side = scene.tile_side; n = 10; half = n*side/2;
    [X,Y] = meshgrid(linspace(-half,half,n+1));
    chk = zeros(n+1,n+1);
    chk(1:n,1:n) = mod(repmat(0:n-1,n,1) + repmat((0:n-1)',1,n), 2);
    ccol = [0.85 0.85 0.85; 0.55 0.55 0.55];
    CData = reshape(permute(ccol(chk(:)+1,:),[1 3 2]), [n+1 n+1 3]);
    surf(ax, X, Y, -scene.floor_z*ones(size(X)), 'CData', CData, ...
         'FaceColor','flat','EdgeColor','none','FaceLighting','none', ...
         'AmbientStrength',1);

    % ---- red cube on the floor.
    p = scene.cube_pos; s = scene.cube_side;
    V = [ -1 -1 -1;  1 -1 -1;  1  1 -1; -1  1 -1;
          -1 -1  1;  1 -1  1;  1  1  1; -1  1  1 ] * (s/2);
    V = V + repmat([p(1) p(2) -p(3)],8,1);
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch(ax,'Vertices',V,'Faces',F,'FaceColor',scene.cube_rgb, ...
          'EdgeColor','none','FaceLighting','none','AmbientStrength',1);

    % ---- optional calibration markers (two-colour).
    if isfield(scene,'markers') && ~isempty(scene.markers)
        m = scene.markers;
        if isfield(scene,'marker_rgb')
            mrgb = scene.marker_rgb;
        else
            mrgb = [1 0 1; 0 1 0];
        end
        for k = 1:size(m,2)
            scatter3(ax, m(1,k), m(2,k), -m(3,k), 120, mrgb(k,:), 'filled');
        end
    end

    sc.ax = ax; sc.f = f;
end

function clear_render_scene()
    % Force the next render to rebuild its cached scene.
    clear render
end

function key = scene_key(scene)
    key = {scene.floor_z, scene.tile_side, scene.cube_pos(:)', ...
           scene.cube_side, scene.cube_rgb, ...
           (isfield(scene,'markers') && ~isempty(scene.markers))};
end

function out = resize_nn(in, h, w)
    [ih, iw, ~] = size(in);
    rr = max(1, round(linspace(1, ih, h)));
    cc = max(1, round(linspace(1, iw, w)));
    out = in(rr, cc, :);
end

function [camva, rep] = calibrate(K)
% Verify the constructed camva: with camva = 2*atan((H/2)/fx_design) the
% render must put a marker at known NED offset exactly at the design
% projection (K.cx + fx*offset/range, K.cy + fy*offset/range).
    if nargin < 1 || isempty(K), K = intrinsics(); end
    pos = [0;0;0.5]; q = [1 0 0 0];
    [R_nc, t_n] = pose(pos, q, [0;0;0.05]);
    range = 2 - t_n(3);              % boresight distance to the floor
    off = 0.6;                       % marker offset in the camera frame
    mk = [t_n + R_nc*[off;0;range], t_n + R_nc*[0;off;range]];
    scene = struct('floor_z',2,'tile_side',2,'cube_pos',[4;0;2], ...
                   'cube_side',0.3,'cube_rgb',[0.85 0.08 0.08], 'markers',mk);
    camera('reset');
    img = camera('render', R_nc, t_n, K, scene);
    [u1,v1] = centroid_mask(img, img(:,:,1)>0.8 & img(:,:,3)>0.8 & img(:,:,2)<0.3);
    [u2,v2] = centroid_mask(img, img(:,:,2)>0.8 & img(:,:,1)<0.3 & img(:,:,3)<0.3);
    camera('reset');
    du_exp = K.fx*off/range; dv_exp = K.fy*off/range;
    du = u1 - K.cx; dv = v2 - K.cy;
    rep.u = [u1 u2]; rep.v = [v1 v2]; rep.camva = K.camva;
    rep.du_err_px = du - du_exp; rep.dv_err_px = dv - dv_exp;
    fprintf('calibrate: camva=%.3f  du=%.2f (exp %.2f, err %+.2f px)  dv=%.2f (exp %.2f, err %+.2f px)  v1-cy=%.2f u2-cx=%.2f\n', ...
            K.camva, du, du_exp, rep.du_err_px, dv, dv_exp, rep.dv_err_px, ...
            v1-K.cy, u2-K.cx);
    camva = K.camva;
end

function [u,v] = centroid_mask(img, msk)
    [rr,cc] = find(msk);
    if isempty(rr), u = NaN; v = NaN; return; end
    u = mean(cc); v = mean(rr);
end
