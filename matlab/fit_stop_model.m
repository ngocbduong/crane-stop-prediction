function model = fit_stop_model(S, P, only)
% FIT_STOP_MODEL  Learns from earlier stops how to predict the next ones.
%   Candidates:  simple              one formula, measured speed   predict_stop_simple
%                blend               mean of simple and shaping
%                shaping             command shaping (or none)     predict_stop
%                feedback            same gains for both axes      predict_stop_feedback
%                feedback per axis   gains per axis                predict_stop_feedback
%   They are compared by cross-validation over S.group inside the training stops.
%   The simple formula is kept unless another one is at least P.margin better.
%   With a third argument that kind is fitted without a comparison.
%   Fields of S: group axis on v hook d angle rate u, one row per stop.
%   Optional: low high watched = lowest and highest load position after the stop,
%   m from the release point, and for how many seconds it was watched.

if nargin > 2, model = fitKind(only, S, P); return, end
kinds = {'simple', 'blend', 'shaping', 'feedback', 'feedback per axis'};
groups = unique(S.group)';
model.score = zeros(1, 5);
for kind = 1:5
    e = zeros(size(S.d));
    for k = groups
        held = S.group == k;
        e(held) = S.d(held) - run_stop_model(fitKind(kinds{kind}, part(S, ~held), P), part(S, held), P);
    end
    model.score(kind) = mean(min(abs(e), P.clip) .^ 1.3);
    errors{kind} = e; %#ok<AGROW>
end
[best, kind] = min(model.score);
if best > (1 - P.margin) * model.score(1), kind = 1; end
chosen = fitKind(kinds{kind}, S, P);
for f = fieldnames(chosen)', model.(f{1}) = chosen.(f{1}); end

% Uncertainty flag and 95 % band. The flag compares the measured speed with the
% speed the buttons should give; the band comes from the held-out errors above.
shaping = fitKind('shaping', S, P);
model.shaping = shaping.q;
[~, mismatch] = run_stop_model(shaping, S, P);
m = sort(mismatch);
model.limit = max(0.05, m(ceil(0.98 * numel(m))));
r = sort(abs(errors{kind}(mismatch <= model.limit)));
model.band = r(min(numel(r), ceil(0.95 * (numel(r) + 1))));

% Load zone: farthest distance of the load from the predicted point, 95 %.
model.zone = NaN;
if isfield(S, 'low')
    center = S.d - errors{kind};
    far = max(abs(S.low - center), abs(S.high - center));
    r = sort(far(mismatch <= model.limit & S.watched >= P.watch));
    model.zone = r(min(numel(r), ceil(0.95 * (numel(r) + 1))));
end
end

function model = fitKind(kind, S, P)
model.kind = kind; model.q = [];
feedbackStarts = {[1.5 -0.5 -0.5 0.3 0.4], [2.5 -4 -1 0 1]};
if strcmp(kind, 'simple')
    return
elseif strcmp(kind, 'shaping')
    model.q = levenberg(@(q, T) runWith('shaping', q, T, P), S, {[0.1 P.lengthSum 0.5]}, P.clip);
elseif strcmp(kind, 'blend')
    shaping = fitKind('shaping', S, P);
    model.q = shaping.q;
    gap = sort(abs(run_stop_model(shaping, S, P) - run_stop_model(fitKind('simple', S, P), S, P)));
    model.maxGap = max(0.05, gap(ceil(0.98 * numel(gap))));
elseif strcmp(kind, 'feedback')
    model.q = levenberg(@(q, T) runWith('feedback', q, T, P), S, feedbackStarts, P.clip);
else
    model.q = zeros(2, 5);
    for a = 1:2
        T = part(S, S.axis == a);
        model.q(a, :) = levenberg(@(q, U) runWith('feedback', q, U, P), T, feedbackStarts, P.clip);
    end
end
end

function d = runWith(kind, q, S, P)
d = run_stop_model(struct('kind', kind, 'q', q), S, P);
end

function best = levenberg(f, S, starts, clip)
% Robust least squares (Levenberg-Marquardt with Huber weights).
limit = clip / 3; bestCost = inf; best = starts{1};
huber = @(e) sum((abs(e) < limit) .* e.^2 + (abs(e) >= limit) .* (2 * limit * abs(e) - limit^2));
for s = 1:numel(starts)
    q = starts{s}; e = f(q, S) - S.d; c = huber(e); mu = 0.01;
    for it = 1:12
        J = zeros(numel(e), numel(q));
        for i = 1:numel(q)
            step = 0.01 * max(abs(q(i)), 0.1); t = q; t(i) = t(i) + step;
            J(:, i) = (f(t, S) - S.d - e) / step;
        end
        w = 1 ./ max(1, abs(e) / limit);
        A = J' * (J .* w); g = J' * (w .* e); gain = 0;
        for try_ = 1:4
            z = sqrt(diag(A)) + 1e-9; t = q - ((A ./ (z * z') + max(mu, 1e-8) * eye(numel(z))) \ (g ./ z) ./ z)';
            n = f(t, S) - S.d; cn = huber(n);
            if cn < c
                gain = (c - cn) / c; q = t; e = n; c = cn; mu = mu / 6;
                break
            end
            mu = mu * 6;
        end
        if gain < 1e-3, break, end
    end
    if c < bestCost, bestCost = c; best = q; end
end
end

function T = part(S, rows)
T = S;
for f = fieldnames(S)', T.(f{1}) = S.(f{1})(rows, :); end
end
