function q = eul_to_quat(roll, pitch, yaw)
%EUL_TO_QUAT  Roll-pitch-yaw to a unit quaternion [w x y z].
%
%   q = EUL_TO_QUAT(roll, pitch, yaw) composes the rotation
%       R = Rz(yaw) * Ry(pitch) * Rx(roll)
%   which matches the convention of lib/quatern.m (Rq = NED <- BODY), so
%   quatern(q) reproduces R.  Angles are in radians.
%
%   Used by the offline harness to give the point-mass vehicle an attitude:
%   the camera boresight is body-z, so roll/pitch tilt it and the
%   back-projection becomes attitude-coupled, as in the real plant.
    qx = sin(roll/2);   cx = cos(roll/2);
    qy = sin(pitch/2);  cy = cos(pitch/2);
    qz = sin(yaw/2);    cz = cos(yaw/2);
    w  = cx*cy*cz + qx*qy*qz;
    x  = qx*cy*cz - cx*qy*qz;
    y  = cx*qy*cz + qx*cy*qz;
    z  = cx*cy*qz - qx*qy*cz;
    q  = [w x y z];
    q  = q / norm(q);
end
