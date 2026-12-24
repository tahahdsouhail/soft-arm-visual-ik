function s = smoothstep_sigmoid_step4(t, a, t50, tr)
%SMOOTHSTEP_SIGMOID_STEP4
% Smooth sigmoid-like transition used for motor babbling.
%
% Inputs:
%   t   : local time inside segment [s]
%   a   : amplitude scale (usually 1)
%   t50 : midpoint time [s]
%   tr  : rise-time shaping parameter [s]
%
% Output:
%   s in approximately [0, a]

    s = a ./ (1 + exp(-(t - t50) ./ max(tr, 1e-9)));
end