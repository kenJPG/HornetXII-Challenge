function d = sim_camera_step(pos_ned, q_wxyz)
%SIM_CAMERA_STEP  Single Simulink entry point for the bottom camera.
%
%   Renders the scene, detects the cube, and returns a 4x1
%   [valid; u; v; area_px].  The image never becomes a Simulink signal, so
%   there is no image-bus plumbing and no Video Viewer block anywhere.
%
%   Called by the "Camera" Interpreted MATLAB Fcn block in the model with
%   u = mux(eta, eta Q) = [x;y;z; qw;qx;qy;qz].
%
%   Optional live display: if the global CAMERA_LIVE is true, each rendered
%   frame is pushed to a visible figure (position overlay) for screen
%   recording.  Off by default; normal sims are unaffected.
    global CAMERA_LIVE
    persistent K scene imh txh tick
    if isempty(K)
        K = camera('K');
        scene = struct('floor_z',   evalin('base','Environment.seafloordepth'), ...
                       'tile_side', evalin('base','Environment.seafloortileside'), ...
                       'cube_pos',  evalin('base','Environment.target.pos'), ...
                       'cube_side', evalin('base','Environment.target.side'), ...
                       'cube_rgb',  evalin('base','Environment.target.colour'));
    end
    if isempty(tick), tick = 0; end
    tick = tick + 1;
    [R_nc, t_n] = camera('pose', pos_ned, q_wxyz, [0;0;0.05]);
    img = camera('render', R_nc, t_n, K, scene);
    det = detect_red_blob(img);
    if ~isempty(CAMERA_LIVE) && CAMERA_LIVE
        if isempty(imh) || ~ishandle(imh)
            f = figure('Name','HornetXII bottom camera (live)', 'Color','k', ...
                       'Position',[60 60 720 560], 'MenuBar','none');
            ax = axes(f,'Position',[0 0 1 1],'Color','k','XTick',[],'YTick',[],'ZTick',[]);
            imh = image(ax, img); set(ax,'Visible','off');
            txh = text(ax, 14, K.height-22, '', 'Color','w', 'FontSize',16, ...
                       'FontWeight','bold', 'HorizontalAlignment','left');
            drawnow;
        else
            set(imh, 'CData', img);
            if det.valid
                st = sprintf('t = %.1f s   pos = (%.2f, %.2f, %.2f)   DETECTED (u=%d, v=%d)', ...
                    (tick-1)*0.1, pos_ned(1), pos_ned(2), pos_ned(3), round(det.u), round(det.v));
            else
                st = sprintf('t = %.1f s   pos = (%.2f, %.2f, %.2f)', ...
                    (tick-1)*0.1, pos_ned(1), pos_ned(2), pos_ned(3));
            end
            set(txh, 'String', st);
            drawnow;
        end
    end
    % The Interpreted MATLAB Fcn block rejects NaN/Inf outputs, so emit
    % finite placeholders when nothing is detected (u/v are meaningless
    % then; the Mission block keys on det(1) > 0.5).
    if det.valid
        d = [1; det.u; det.v; det.area_px];
    else
        d = [0; 0; 0; 0];
    end
end
