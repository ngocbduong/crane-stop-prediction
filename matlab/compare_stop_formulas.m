function out = compare_stop_formulas()
% COMPARE_STOP_FORMULAS  Which formula predicts the stop of the real crane best?
%   Every formula is fitted on three load cycles and tested on the fourth. All
%   stops count, none is left out. Score: lower is better; it limits the effect
%   of single large misses (error capped at P.clip).

P = struct('g', 9.81, 'dt', 0.05, 'vMax', [0.574 0.427], 'scale', [0.939 1.012], 'ramp', 0.12, ...
    'lengthSum', 4.4, 'damping', 0.03, 'horizon', 16, 'clip', 0.15, 'margin', 0.2, 'watch', 3.6);
M = dlmread('ilmatar_stops.csv', ',', 1, 0); L = dlmread('ilmatar_load.csv', ',', 1, 0); %#ok<DLMRD>
names = {'simple formula', 'standard T/CPARK 8-2020', 'simple, two gains fitted', 'speed curve', ...
    'speed, mass and rope length', 'simple + sway at release', 'shaping model', 'blend simple + shaping'};
for on = [1 0]
    r = M(:, 3) == on;
    S = struct('group', M(r,1), 'axis', M(r,2), 'on', M(r,3), 'v', M(r,4), 'hook', M(r,5), 'd', M(r,8), ...
        'angle', M(r,9), 'rate', M(r,10), 'mass', L(r,5) / 1000, 'u', M(r,11:end));
    fast = abs(S.v) >= 0.1;
    fprintf('\nSway control %d (1 = on): %d stops, %d of them at 0.1 m/s or faster\n', on, sum(r), sum(fast));
    fprintf('  %-29s %6s %7s %6s %6s %12s %6s   score per cycle\n', 'Error, cm', 'score', 'median', '95 %', 'max', 'fast median', '95 %');
    for i = 1:numel(names)
        e = zeros(size(S.d)); g = unique(S.group)'; each = zeros(1, numel(g));
        for k = 1:numel(g)
            t = S.group == g(k);
            e(t) = S.d(t) - formula(i, part(S, ~t), part(S, t), P);
            each(k) = score(e(t), P);
        end
        fprintf('  %-29s %6.2f %7.1f %6.1f %6.1f %12.1f %6.1f  %s\n', names{i}, score(e, P), 100 * median(abs(e)), ...
            100 * q95(e), 100 * max(abs(e)), 100 * median(abs(e(fast))), 100 * q95(e(fast)), sprintf('%6.1f', each));
        out.(sprintf('on%d', on))(i) = struct('name', names{i}, 'error', e);
    end
end
end

function d = formula(i, T, S, P)          % fit on T, predict S
simple = @(Q) predict_stop_simple(Q.v, Q.hook, Q.axis, Q.on, P);
brake = @(Q) predict_stop_simple(Q.v, Q.hook, Q.axis, 0, P);
len = @(Q) P.lengthSum - Q.hook; square = @(Q) Q.v .* abs(Q.v);
switch i
    case 1, d = simple(S);
    case 2, d = simple(S) - 0.5 * S.on .* brake(S);   % each half brakes at full rate
    case 3, d = simple(S) + fitted(@(Q) [Q.v brake(Q)], T, S, T.d - simple(T));
    case 4, d = fitted(@(Q) [Q.v square(Q)], T, S, T.d);
    case 5, d = fitted(@(Q) [Q.v square(Q) Q.v .* Q.mass Q.v .* (len(Q) - 3)], T, S, T.d);
    case 6, d = simple(S) + fitted(@(Q) [len(Q) .* Q.angle len(Q) .* Q.rate], T, S, T.d - simple(T));
    case 7, d = run_stop_model(fit_stop_model(T, P, 'shaping'), S, P);
    case 8, d = run_stop_model(fit_stop_model(T, P, 'blend'), S, P);
end
end

function d = fitted(columns, T, S, y)     % least absolute deviations
X = columns(T); w = ones(size(y));
for i = 1:30
    A = X .* w; z = (A' * A + 1e-9 * eye(size(A, 2))) \ (A' * (y .* w));
    w = 1 ./ sqrt(max(abs(y - X * z), 0.01));
end
d = columns(S) * z;
end

function s = score(e, P), s = 1000 * mean(min(abs(e), P.clip) .^ 1.3); end
function x = q95(e), a = sort(abs(e)); x = a(ceil(0.95 * numel(a))); end
function T = part(S, rows)
for f = fieldnames(S)', T.(f{1}) = S.(f{1})(rows, :); end
end
