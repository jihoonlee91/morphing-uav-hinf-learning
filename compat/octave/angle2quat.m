function q = angle2quat(r1, r2, r3, rotationSequence)
%ANGLE2QUAT  Euler angles to quaternion (GNU Octave stand-in).
%   q = ANGLE2QUAT(yaw, pitch, roll) returns the scalar-first quaternion
%   [q0 q1 q2 q3] (one row per angle set) for the 'ZYX' rotation sequence,
%   the only sequence this repository uses. Same convention as the
%   Aerospace Toolbox function: quat2dcm(angle2quat(psi, theta, phi)) is the
%   NED-to-body direction cosine matrix.

if nargin > 3 && ~strcmpi(rotationSequence, 'ZYX')
    error('angle2quat:sequence', 'Only the ZYX rotation sequence is implemented.');
end

r1 = r1(:)/2;  r2 = r2(:)/2;  r3 = r3(:)/2;
c1 = cos(r1);  s1 = sin(r1);
c2 = cos(r2);  s2 = sin(r2);
c3 = cos(r3);  s3 = sin(r3);

q = [c1.*c2.*c3 + s1.*s2.*s3, ...
     c1.*c2.*s3 - s1.*s2.*c3, ...
     c1.*s2.*c3 + s1.*c2.*s3, ...
     s1.*c2.*c3 - c1.*s2.*s3];
end
