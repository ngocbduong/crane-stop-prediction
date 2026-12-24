function results = stop_prediction_test(P)
% STOP_PREDICTION_TEST  Checks stop-position prediction for a crane with anti-sway.
%
%   stop_prediction_test            run with the parameters below
%   stop_prediction_test(P)         override fields, e.g. P.ramp = 0.3
%
% Two different anti-sway controllers stand in for the unknown real one. Three
% predictors estimate how far the crane travels after the button is released:
%   1. braking formula v^2/(2a)
%   2. forward simulation of an assumed controller (feedback, wrong gains)
%   3. regression on the button history, learned from earlier stops
% Base MATLAB only (no toolboxes); also runs in GNU Octave.

if nargin < 1, P = struct(); end
P = defaults(P, struct( ...
    'g', 9.81, ...
    'speeds', [0.067 0.67], ...  % slow and fast button step, m/s
    'ramp', 0.25, ...            % command ramp, m/s^2
    'aMax', 0.7, ...             % drive acceleration limit, m/s^2
    'rope', [3 14], ...          % rope length range, m
    'damping', 0.03, ...         % natural sway damping, 1/s
    'delay', 0.1, ...            % radio and drive delay, s
    'zeta', 0.7, ...             % damping ratio of the feedback controller
    'pole', 0.7, ...             % its speed pole, relative to the pendulum frequency
    'driveLag', 0.15, ...        % speed drive lag with input shaping, s
    'gainError', 0.25, ...       % error of the assumed gains in predictor 2
    'speedNoise', 0.005, ...     % speed sensor, m/s (standard deviation)
    'ropeNoise', 0.02, ...       % rope length sensor, relative
    'kickShare', 0.3, ...        % share of runs where the load gets pushed
    'nTrain', 200, 'nBand', 400, 'nTest', 1000, ...
    'history', 40, 'after', 30, 'dt', 0.01, 'seed', 1, 'plot', true));
seedRandom(P.seed);

kinds = {'feedback', 'shaper'};
results = struct();
for k = 1:numel(kinds)
    train = addNoise(simulate(kinds{k}, P.nTrain, P), P);
    band = addNoise(simulate(kinds{k}, P.nBand, P), P);
    test = addNoise(simulate(kinds{k}, P.nTest, P), P);

    c = ridge_(features(train, P), train.d);
    r = sort(abs(band.d - features(band, P) * c));
    q = r(min(numel(r), ceil(0.95 * (numel(r) + 1))));   % conformal 95 % band

    e = [test.d - test.v .* abs(test.v) / (2 * P.ramp), ...
         test.d - assumedModel(test, P), ...
         test.d - features(test, P) * c];
    names = {'v^2/2a', 'assumed model', 'button history'};

    fprintf('\nTrue anti-sway: %s. Travel after release: median %.0f cm\n', kinds{k}, 100 * median(abs(test.d)));
    fprintf('  %-16s %8s %8s %8s\n', 'Predictor', 'median', '95 %', 'max');
    for i = 1:3
        a = sort(abs(e(:, i))) * 100;
        fprintf('  %-16s %8.1f %8.1f %8.1f cm\n', names{i}, median(a), a(ceil(0.95 * end)), a(end));
    end
    covered = 100 * mean(abs(e(:, 3)) <= q);
    fprintf('  95 %% band: +-%.1f cm, covers %.1f %% of the test stops\n', 100 * q, covered);
    results.(kinds{k}) = struct('error', e, 'band', q, 'covered', covered, 'travel', test.d);
end
if P.plot, drawResults(results, kinds, P); end
end

function P = defaults(P, D)
names = fieldnames(P);
for i = 1:numel(names)
    if ~isfield(D, names{i}), error('Unknown parameter: %s', names{i}); end
    D.(names{i}) = P.(names{i});
end
P = D;
end

function seedRandom(seed)
if exist('OCTAVE_VERSION', 'builtin')
    rand('twister', seed); randn('twister', seed); %#ok<RAND>
else
    rng(seed);
end
end

function u = buttonPresses(n, P)
% Random operator input; the button is always held right before the release.
nH = round(P.history / P.dt);
slow = P.speeds(1); fast = P.speeds(2);
any_ = [0 slow fast fast fast -fast -slow];
held = [slow fast fast -fast];
u = zeros(n, nH);
for i = 1:n
    t = 0;
    while t < nH
        len = round((1 + 8 * rand) / P.dt);
        u(i, t+1:min(nH, t+len)) = any_(ceil(rand * numel(any_)));
        t = t + len;
    end
    len = round((0.5 + 7.5 * rand) / P.dt);
    u(i, end-len+1:end) = held(ceil(rand * numel(held)));
end
end

function D = simulate(kind, n, P)
% Runs n random jobs at once; D.d is the travel from release to rest.
% th'' = -(g sin th + a cos th)/L - damping*th',  a = trolley acceleration
dt = P.dt; nH = round(P.history / dt); nP = round(P.after / dt);
L = P.rope(1) + diff(P.rope) * rand(n, 1);
u = [buttonPresses(n, P), zeros(n, nP)];
wn = sqrt(P.g ./ L); p = P.pole * wn;
half = round(pi ./ wn / dt);                       % half a pendulum period, steps
lag = round(P.delay / dt);
[x, v, th, w, ref] = deal(zeros(n, 1));
past = zeros(n, nH + nP);
kickStep = nH / 2 + ceil(rand(n, 1) * nH / 2);
kick = (rand(n, 1) < P.kickShare) .* randn(n, 1) * 0.03 .* wn;
for t = 1:nH + nP
    ref = ref + limit(u(:, max(t - lag, 1)) - ref, P.ramp * dt);
    past(:, t) = ref;
    if strcmp(kind, 'feedback')
        a = p .* (ref - v) + 2 * P.zeta * wn .* L .* (p .* th + w);
    else                                           % zero-vibration input shaper
        old = zeros(n, 1);
        ok = t > half;
        old(ok) = past(sub2ind(size(past), find(ok), t - half(ok)));
        a = ((ref + old) / 2 - v) / P.driveLag;
    end
    a = limit(a, P.aMax);
    w = w + dt * (-(P.g * sin(th) + a .* cos(th)) ./ L - P.damping * w) + kick .* (kickStep == t);
    th = th + dt * w;
    v = v + dt * a;
    x = x + dt * v;
    if t == nH
        D = struct('L', L, 'u', u(:, 1:nH), 'v', v, 'th', th, 'w', w, 'ref', ref);
        x0 = x;
    end
end
D.d = x - x0;
end

function D = addNoise(D, P)
D.v = D.v + P.speedNoise * randn(size(D.v));
D.L = D.L .* (1 + P.ropeNoise * randn(size(D.L)));
end

function X = features(D, P)
% Ramped button command, averaged over windows that scale with T = sqrt(L/g),
% plus speed and sway at release. No knowledge of the controller is used.
[n, nH] = size(D.u);
T = sqrt(D.L / P.g);
c = zeros(n, 1);
ramped = zeros(n, nH);
for t = 1:nH
    c = c + limit(D.u(:, t) - c, P.ramp * P.dt);
    ramped(:, t) = c;
end
total = [zeros(n, 1), cumsum(ramped, 2) * P.dt];
nWin = 14;
edge = 8 * ((0:nWin) / nWin) .^ 1.5;
upTo = zeros(n, nWin + 1);
for i = 1:nWin + 1
    col = min(max(nH - round(edge(i) * T / P.dt), 0), nH) + 1;
    upTo(:, i) = total(sub2ind(size(total), (1:n)', col));
end
X = [c .* abs(c) / (2 * P.ramp), c, D.u(:, end), upTo(:, 1:end-1) - upTo(:, 2:end), ...
     D.v .* T, D.v, D.L .* sin(D.th), D.L .* D.w .* T];
end

function c = ridge_(X, y)
s = std(X)' + 1e-9;
A = X ./ s';
c = (A' * A + 1e-3 * numel(y) * eye(size(A, 2))) \ (A' * y) ./ s;
end

function d = assumedModel(D, P)
% Forward simulation with a feedback controller whose gains are off by gainError.
wn = sqrt(P.g ./ D.L);
p = P.pole * wn * (1 - P.gainError);
z = P.zeta * (1 - P.gainError);
v = D.v; th = D.th; w = D.w; ref = D.ref; d = zeros(size(v));
for t = 1:round(P.after / P.dt)
    ref = ref - limit(ref, P.ramp * P.dt);
    a = limit(p .* (ref - v) + 2 * z * wn .* D.L .* (p .* th + w), P.aMax);
    w = w + P.dt * (-(P.g * sin(th) + a .* cos(th)) ./ D.L);
    th = th + P.dt * w;
    v = v + P.dt * a;
    d = d + P.dt * v;
end
end

function y = limit(x, m)
y = max(-m, min(m, x));
end

function drawResults(results, kinds, P)
figure('Name', 'Stop prediction', 'Color', 'w');
for k = 1:numel(kinds)
    r = results.(kinds{k});
    subplot(1, numel(kinds), k);
    n = size(r.error, 1);
    semilogx(100 * sort(abs(r.error)) + 0.01, 100 * (1:n)' / n, 'LineWidth', 2);
    grid on; xlim([0.1 400]); ylim([0 100]);
    xlabel('Error, cm'); ylabel('Stops within this error, %');
    title(sprintf('True anti-sway: %s', kinds{k}));
    legend({'v^2/2a', 'Assumed model', sprintf('Button history (%d stops)', P.nTrain)}, 'Location', 'northwest');
end
end
