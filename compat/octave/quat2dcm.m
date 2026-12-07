function dcm = quat2dcm(q)
%QUAT2DCM  Quaternion to direction cosine matrix (GNU Octave stand-in).
%   dcm = QUAT2DCM(q) converts the scalar-first quaternions in the rows of
%   the N-by-4 array q to 3-by-3-by-N direction cosine matrices, with the
%   Aerospace Toolbox convention: for the attitude quaternion of an aircraft
%   the result maps NED components to body components. q is normalized first.

q  = quatnormalize(q);
n  = size(q, 1);
q0 = reshape(q(:,1), 1, 1, n);
q1 = reshape(q(:,2), 1, 1, n);
q2 = reshape(q(:,3), 1, 1, n);
q3 = reshape(q(:,4), 1, 1, n);

dcm = zeros(3, 3, n);
dcm(1,1,:) = q0.^2 + q1.^2 - q2.^2 - q3.^2;
dcm(1,2,:) = 2*(q1.*q2 + q0.*q3);
dcm(1,3,:) = 2*(q1.*q3 - q0.*q2);
dcm(2,1,:) = 2*(q1.*q2 - q0.*q3);
dcm(2,2,:) = q0.^2 - q1.^2 + q2.^2 - q3.^2;
dcm(2,3,:) = 2*(q2.*q3 + q0.*q1);
dcm(3,1,:) = 2*(q1.*q3 + q0.*q2);
dcm(3,2,:) = 2*(q2.*q3 - q0.*q1);
dcm(3,3,:) = q0.^2 - q1.^2 - q2.^2 + q3.^2;
end
