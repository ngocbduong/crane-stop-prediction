function out = ilmatar_stop_test(file)
% ILMATAR_STOP_TEST  Tests predict_stop on real stops of the Ilmatar crane.
%   Each load cycle is predicted with parameters fitted on the other cycles.
%   Data: Ala-Laurinaho & Keski-Heikkila, https://zenodo.org/records/6907569
%   (CC-BY 4.0), prepared by analysis/ilmatar_dataset.py. Base MATLAB only.

if nargin < 1, file = 'ilmatar_stops.csv'; end
M = dlmread(file, ',', 1, 0); %#ok<DLMRD>
S = struct('cycle', M(:,1), 'axis', M(:,2), 'on', M(:,3) == 1, 'v', M(:,4), ...
    'hook', M(:,5), 'd', M(:,8), 'u', M(:,11:end));

base = struct('g', 9.81, 'dt', 0.05, ...
    'vMax', [0.574 0.427], ...   % top speed as shown by the speed signal, m/s
    'scale', [0.939 1.012], ...  % real movement / speed signal
    'ramp', 0.12, ...            % measured acceleration and braking, m/s^2
    'delay', 0.1, ...            % fitted, s; also absorbs log timing, so it can be < 0
    'lengthSum', 4.4, ...        % pendulum length + hook height, fitted, m
    'correction', 0.5);          % weight of the measured speed error, fitted, s

out = struct('on', [], 'off', []); names = {'off', 'on'};
for mode = [1 0]
    use = find(S.on == mode); d = S.d(use); c = S.cycle(use);
    err = zeros(size(d)); mismatch = err; band = err; limit = err;
    fprintf('\nSway control %s: %d stops, travel median %.1f cm, max %.0f cm\n', ...
        upper(names{mode+1}), numel(use), 100*median(abs(d)), 100*max(abs(d)));
    for k = unique(c)'
        train = use(c ~= k); test = c == k;
        P = fitModel(S, train, mode, base);
        [e, dv] = errors(S, train, mode, P);
        lim = max(0.05, quantile_(dv, 0.98));         % flag limit, from training only
        r = sort(abs(e(dv <= lim)));
        [err(test), mismatch(test)] = errors(S, use(test), mode, P);
        limit(test) = lim;
        band(test) = r(min(numel(r), ceil(0.95 * (numel(r) + 1))));
        fprintf('  cycle %d: delay %.2f s, length+height %.2f m, correction %.2f s, flag above %.3f m/s\n', ...
            k, P.delay, P.lengthSum, P.correction, lim);
    end
    ok = mismatch <= limit; far = abs(d) > 0.3;
    fprintf('  %-34s %4s %7s %7s %7s\n', 'Error, cm', 'n', 'median', '95 %', 'max');
    report('all stops', err);
    report('not flagged', err(ok));
    report('not flagged, travel over 30 cm', err(ok & far));
    fprintf('  95 %% band +-%.1f cm covers %.0f %% of the unflagged stops\n', ...
        100*median(band), 100*mean(abs(err(ok)) <= band(ok)));
    out.(names{mode+1}) = struct('error', err, 'travel', d, 'flagged', ~ok, 'band', band);
end
end

function P = fitModel(S, rows, mode, P)
start = [P.delay, P.lengthSum, P.correction];
cost = @(q) mean(min(abs(errors(S, rows, mode, setP(P, q))), 0.15) .^ 1.3) + 1e-3 * max(0, -q(1));
best = fminsearch(cost, start, optimset('TolX', 1e-3, 'TolFun', 1e-7, 'MaxFunEvals', 250, 'Display', 'off'));
P = setP(P, best);
end

function P = setP(P, q)
P.delay = q(1); P.lengthSum = q(2); P.correction = q(3);
end

function [e, dv] = errors(S, rows, mode, P)
[travel, speed] = predict_stop(S.u(rows, :), S.v(rows), S.hook(rows), S.axis(rows), mode == 1, P);
e = S.d(rows) - travel; dv = abs(S.v(rows) - speed);
end

function q = quantile_(x, p)
x = sort(x); q = x(max(1, ceil(p * numel(x))));
end

function report(name, e)
if isempty(e), return, end
a = 100 * sort(abs(e));
fprintf('  %-34s %4d %7.1f %7.1f %7.1f\n', name, numel(a), median(a), a(ceil(0.95 * numel(a))), a(end));
end
