function travel = predict_stop_feedback(q, v, vc, angle, rate, len, P)
% PREDICT_STOP_FEEDBACK  Travel after release for a crane that damps sway with
% feedback: simulates the trolley and the hanging load until they are at rest.
%   v, vc         measured speed and ramped speed command at the release, m/s
%   angle, rate   rope angle (load ahead = positive) and its rate, rad and rad/s
%   len           pendulum length, m
%   q             controller, fitted: speed gain, angle gain, rate gain,
%                 dependence of the speed gain on rope length, acceleration limit

h = 0.05; wn = sqrt(P.g ./ len);
k0 = min(abs(q(1)) * wn .^ max(-1, min(1, q(4))), 0.9 / h);
k1 = q(2) * P.g; k2 = q(3) * P.g ./ wn; top = 0.05 + abs(q(5));
travel = zeros(size(v));
for i = 1:round(P.horizon / h)           % midpoint method
    mid = toZero(vc, P.ramp * h / 2);
    [a, b] = forces(v, vc, angle, rate);
    vm = v + h / 2 * a; am = angle + h / 2 * rate; rm = rate + h / 2 * b;
    [a, b] = forces(vm, mid, am, rm);
    travel = travel + h * vm;
    v = v + h * a; angle = angle + h * rm; rate = rate + h * b;
    vc = toZero(vc, P.ramp * h);
end
travel(~isfinite(travel)) = 9;           % unstable controller: reject in the fit

    function [a, b] = forces(v, vc, angle, rate)
        a = max(-top, min(top, -(k0 .* (v - vc) + k1 * angle + k2 .* rate)));
        b = -(a .* cos(angle) + P.g * sin(angle)) ./ len - P.damping * rate;
    end
end

function x = toZero(x, step)
x = x - max(-step, min(step, x));
end
