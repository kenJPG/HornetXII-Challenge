function d = sim_camera_step(pos_ned, q_wxyz)
%SIM_CAMERA_STEP  Single Simulink entry point for the bottom camera.
%
%   Renders the scene, detects the cube, and returns a 4x1
%   [valid; u; v; area_px].  The image never becomes a Simulink signal, so
%   there is no image-bus plumbing and no Video Viewer block anywhere.
%
%   Called by the "Camera" Interpreted MATLAB Fcn block in the model with
%   u = mux(eta, eta Q) = [x;y;z; qw;qx;qy;qz].
    persistent K scene
    if isempty(K)
        K = camera('K');
        scene = struct('floor_z',   evalin('base','Environment.seafloordepth'), ...
                       'tile_side', evalin('base','Environment.seafloortileside'), ...
                       'cube_pos',  evalin('base','Environment.target.pos'), ...
                       'cube_side', evalin('base','Environment.target.side'), ...
                       'cube_rgb',  evalin('base','Environment.target.colour'));
    end
    [R_nc, t_n] = camera('pose', pos_ned, q_wxyz, [0;0;0.05]);
    det = detect_red_blob(camera('render', R_nc, t_n, K, scene));
    % The Interpreted MATLAB Fcn block rejects NaN/Inf outputs, so emit
    % finite placeholders when nothing is detected (u/v are meaningless
    % then; the Mission block keys on det(1) > 0.5).
    if det.valid
        d = [1; det.u; det.v; det.area_px];
    else
        d = [0; 0; 0; 0];
    end
end
