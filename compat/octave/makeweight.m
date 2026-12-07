function W = makeweight(dcgain, wc, hfgain)
%MAKEWEIGHT  First-order shaping weight (GNU Octave stand-in).
%   W = MAKEWEIGHT(dcgain, wc, hfgain) returns the stable first-order
%   continuous-time weight with gain dcgain at DC, hfgain at high frequency
%   and gain 1 at frequency wc. W = MAKEWEIGHT(dcgain, [freq mag], hfgain)
%   puts gain mag at frequency freq instead. Same weight as the Robust
%   Control Toolbox function for continuous time and order 1.

if numel(wc) == 2
    freq = wc(1);
    mag  = wc(2);
else
    freq = wc;
    mag  = 1;
end
if ~((dcgain < mag && mag < hfgain) || (hfgain < mag && mag < dcgain))
    error('makeweight:gains', 'The gain at the crossover frequency must lie strictly between dcgain and hfgain.');
end

% W(s) = (hfgain*s + dcgain*p)/(s + p) has |W(j*freq)| = mag for this pole.
p = freq*sqrt((mag^2 - hfgain^2)/(dcgain^2 - mag^2));
W = tf([hfgain, dcgain*p], [1, p]);
end
