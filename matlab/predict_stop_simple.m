function travel = predict_stop_simple(v, hook, axisNo, swayOn, P)
% PREDICT_STOP_SIMPLE  Travel after button release from the measured speed only.
%   travel = v^2 / (2 * braking) + (sway control on) * v * (sway period) / 4
% The second term is there because sway control brakes in two halves, the second
% one half a sway period later. Nothing is fitted.

half = pi * sqrt(max(P.lengthSum - hook, 0.3) / P.g);
travel = v .* abs(v) / (2 * P.ramp) + swayOn .* v .* half / 2;
travel = travel .* reshape(P.scale(axisNo), [], 1);
end
