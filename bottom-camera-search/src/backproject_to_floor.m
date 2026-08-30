function [p_ned, ok] = backproject_to_floor(det, R_nc, t_n, K, plane_z)
%BACKPROJECT_TO_FLOOR  Map a detected pixel to a NED point on the seafloor.
%
%   Intersects the camera ray through the detection centroid with the
%   horizontal plane z = plane_z.  Returns p_ned (3x1) and ok.
    p_ned = nan(3,1); ok = false;
    if ~det.valid, return; end
    d_cam = [(det.u - K.cx)/K.fx; (det.v - K.cy)/K.fy; 1];
    d_ned = R_nc * d_cam;
    if abs(d_ned(3)) < 1e-6, return; end      % ray parallel to the plane
    lambda = (plane_z - t_n(3)) / d_ned(3);
    if lambda <= 0, return; end               % plane is behind the camera
    p_ned = t_n + lambda * d_ned;  ok = true;
end
