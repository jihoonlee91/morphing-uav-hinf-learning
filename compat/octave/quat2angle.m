function [r1, r2, r3] = quat2angle(q, rotationSequence)
%QUAT2ANGLE  Quaternion to Euler angles (GNU Octave stand-in).
%   [yaw, pitch, roll] = QUAT2ANGLE(q) inverts angle2quat for the 'ZYX'
%   sequence (the only one this repository uses). q is N-by-4, scalar first.

if nargin > 1 && ~strcmpi(rotationSequence, 'ZYX')
    error('quat2angle:sequence', 'Only the ZYX rotation sequence is implemented.');
end

q = quatnormalize(q);
q0 = q(:,1);  q1 = q(:,2);  q2 = q(:,3);  q3 = q(:,4);

r1 = atan2(2*(q1.*q2 + q0.*q3), q0.^2 + q1.^2 - q2.^2 - q3.^2);
r2 = asin(min(max(-2*(q1.*q3 - q0.*q2), -1), 1));
r3 = atan2(2*(q2.*q3 + q0.*q1), q0.^2 - q1.^2 - q2.^2 + q3.^2);
end
