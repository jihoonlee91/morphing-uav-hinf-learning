function qn = quatnormalize(q)
%QUATNORMALIZE  Unit quaternions (GNU Octave stand-in).
%   qn = QUATNORMALIZE(q) divides each row of the N-by-4 array q by its norm.

qn = q./sqrt(sum(q.^2, 2));
end
