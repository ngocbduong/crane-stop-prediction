function [travel, speedNow] = predict_stop(u, v, hook, axisNo, swayOn, P)
% PREDICT_STOP  Travel after button release, from the recent button history.
%   u       request, one row per release, -1..1, every P.dt s, newest last
%   v       speed signal at the release, m/s
%   hook    hook height, m         axisNo  1 = bridge, 2 = trolley
%   swayOn  true if sway control (ZV input shaping) is active
% speedNow is the speed the model expects right now. If it is far from v, the
% crane is not following the buttons (slow zone, limit) and travel is unreliable.

n = size(u, 1);
after = round(12 / P.dt);
u = [u .* reshape(P.vMax(axisNo), n, 1), zeros(n, after)];
w = zeros(size(u));                       % command after the acceleration ramp
step = P.ramp * P.dt;
for i = 2:size(u, 2)
    w(:, i) = w(:, i-1) + max(-step, min(step, u(:, i) - w(:, i-1)));
end
area = [zeros(n, 1), cumsum(w, 2) * P.dt];
now_ = size(u, 2) - after;

half = pi * sqrt(max(P.lengthSum - hook, 0.3) / P.g);   % half a sway period
if swayOn, share = [0.5 0.5]; lag = [zeros(n, 1), half]; else, share = 1; lag = zeros(n, 1); end
travel = zeros(n, 1); speedNow = zeros(n, 1);
for k = 1:numel(share)
    at = now_ - (lag(:, k) + P.delay) / P.dt;
    travel = travel + share(k) * (area(:, end) - pick(area, at + 1));
    speedNow = speedNow + share(k) * pick(w, at);
end
travel = travel + P.correction * (v - speedNow);
travel = travel .* reshape(P.scale(axisNo), n, 1);
end

function y = pick(a, col)                 % linear interpolation along each row
col = max(1, min(col, size(a, 2) - 0.001));
i = floor(col); f = col - i; r = (1:size(a, 1))';
y = (1 - f) .* a(sub2ind(size(a), r, i)) + f .* a(sub2ind(size(a), r, i + 1));
end
