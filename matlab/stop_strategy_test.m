function out = stop_strategy_test(n, measured)
% STOP_STRATEGY_TEST  Simulation: four ways to stop after the button is released.
%   ramp only    brake at once, no sway control
%   shaping      two half brakes, half a sway period apart; with measured = true the crane
%                then follows the load slowly for some seconds, as the real one does
%   return       drive back to where the trolley was at the release
%   no reverse   stop as short as possible without driving back, damping the sway
% "return" and "no reverse" are one model predictive controller; only the allowed
% speed and the weight on sway differ. The return idea follows patent CN117699663B.
% The simulated crane has a rope length error, sensor noise and offset, delay and
% drive lag that the controller does not know. Simulation only: never tried on a crane.
% With measured = true (default) these errors and the speeds are those found in the log
% of a real crane (see CHECK_SIM_ENVIRONMENT); false gives the first, assumed values.

if nargin < 1, n = 60; end
if nargin < 2, measured = true; end
C = struct('g', 9.81, 'ramp', 0.12, 'vMax', 0.54, 'h', 0.02, 'dt', 0.2, 'N', 60);
ways = {'ramp only', 'shaping', 'return', 'no reverse'};

% Check against the formulas: steady 0.54 m/s, 3 m rope, perfect crane
ideal = struct('L', 3, 'speed', 0.54, 'hold', 12, 'lengthError', 0, 'shaperError', 0, 'offset', 0, 'delay', 0, 'lag', 0, 'noise', 0, 'noiseHold', 1, 'seed', 1, 'k', 0, 'active', 0);
brake = 0.54^2 / (2 * C.ramp); half = pi * sqrt(3 / C.g);
a = simulate('ramp only', ideal, C); b = simulate('shaping', ideal, C); r = simulate('return', ideal, C);
fprintf('Check, m: ramp %.3f (formula %.3f), shaping %.3f (%.3f), return %.3f (0)\n', ...
    a(1), brake, b(1), brake + 0.54 * half / 2, r(1));

s = RandStream('mt19937ar', 'Seed', 2026); speeds = [0.27 0.54];
for i = 1:n
    cases(i) = struct('L', 2 + 2 * rand(s), 'speed', speeds(randi(s, 2)), 'hold', 1 + 6 * rand(s), ...
        'lengthError', 0.2 * rand(s) - 0.1, 'shaperError', 0, 'offset', (0.6 * rand(s) - 0.3) * pi / 180, ...
        'delay', 0.05 + 0.2 * rand(s), 'lag', 0.1, 'noise', 0.2 * pi / 180, 'noiseHold', 1, 'seed', i, 'k', 0, 'active', 0); %#ok<AGROW>
    cases(i).shaperError = cases(i).lengthError;
    if ~measured, continue, end
    c = cases(i); top = 0.54 - 0.11 * mod(i, 2);          % bridge and trolley in turn
    c.L = 3 + 1.3 * (c.L - 2) / 2; c.speed = top * c.speed / 0.54;
    c.shaperError = -0.3 + c.lengthError / 2;             % fits the logged stops best
    c.offset = c.offset / 0.3; c.noise = 0.57 * pi / 180; % up to 1 deg, and 0.57 deg rms
    c.noiseHold = round(0.3 / C.h);                       % one new value per logged sample
    c.delay = c.delay / 5; c.lag = 0.05;                  % together about 0.1 s at most
    if top > 0.5, c.k = 0.30; c.active = 7.0; else, c.k = 0.265; c.active = 5.85; end
    cases(i) = c;
end
fprintf('\n%d releases, median / 95 %%, cm (time in s)\n', n);
fprintf('  %-11s %14s %14s %14s %14s %14s %14s %14s\n', '', 'final travel', 'farthest', 'drives back', ...
    'trolley stops', 'sway left', 'load in 5 cm', 'load in 10 cm');
for k = 1:numel(ways)
    R = zeros(n, 7);
    for i = 1:n, R(i, :) = simulate(ways{k}, cases(i), C); end
    R(:, 1) = abs(R(:, 1));
    out.(strrep(ways{k}, ' ', '_')) = R;
    T = sort(R .* [100 100 100 1 100 1 1]);
    m = [median(T, 1); T(ceil(0.95 * n), :)];
    fprintf('  %-11s', ways{k}); fprintf(' %6.1f /%6.1f', m);
    fprintf('   not in 5 cm within 25 s: %.0f %%\n', 100 * mean(R(:, 6) > 24));
end
end

function r = simulate(way, c, C)
% r = final travel, farthest travel, way driven back, time until the trolley stops, sway after
%     that, time until the load stays within 5 cm and 10 cm of its end (25 s: not reached)
s = RandStream('mt19937ar', 'Seed', c.seed);
Lc = c.L * (1 + c.lengthError);           % rope length the controller believes in
lag = round(pi * sqrt(c.L * (1 + c.shaperError) / C.g) / C.h); wait = round(c.delay / C.h);
first = round(c.hold / C.h); steps = first + round(25 / C.h); every = round(C.dt / C.h);
x = 0; v = 0; th = 0; w = 0; eth = 0; ew = 0; cmd = 0; acc = 0; done = false; x0 = 0;
rp = zeros(1, steps + 1); sent = zeros(1, steps + 1);
X = zeros(1, steps - first); V = X; Y = X;
noise = 0;
planned = strcmp(way, 'return') || strcmp(way, 'no reverse');
if planned, M = planner(Lc, strcmp(way, 'return'), C); end
for i = 1:steps
    if i == first + 1, x0 = x; end
    rp(i + 1) = toward(rp(i), c.speed * (i <= first), C.ramp * C.h);
    old = cmd;
    if strcmp(way, 'ramp only')
        cmd = rp(i + 1);
    elseif i <= first || strcmp(way, 'shaping')
        cmd = (rp(i + 1) + rp(max(1, i + 1 - lag))) / 2;
        if i > first && c.k > 0 && abs(cmd) < 1e-9          % shaping is over: follow the load
            cmd = toward(old, ((i - first) * C.h < c.active) * c.k * th * sqrt(C.g * c.L), C.ramp * C.h);
        end
    else
        if mod(i - first - 1, every) == 0
            [acc, M] = plan(M, [x - x0; cmd; eth; ew], C);
            sway = Lc * hypot(eth, ew * sqrt(Lc / C.g));
            done = done || (abs(cmd) < 0.012 && sway < 0.02 && (~M.back || abs(x - x0) < 0.02));
        end
        if done, cmd = toward(cmd, 0, C.ramp * C.h); else, cmd = cmd + acc * C.h; end
        if ~M.back, cmd = max(cmd, 0); end
    end
    % rope angle estimate: pendulum driven by the command, corrected by the sensor
    if mod(i - 1, c.noiseHold) == 0, noise = c.noise * randn(s); end
    seen = th + c.offset + noise;
    ew = ew + C.h * (-((cmd - old) / C.h + C.g * eth) / Lc - 0.03 * ew); eth = eth + C.h * ew;
    gap = seen - eth; eth = eth + C.h * 0.8 * gap; ew = ew + C.h * 0.3 * gap;
    % the crane itself
    sent(i + 1) = cmd; u = sent(max(1, i + 1 - wait));
    if c.lag > 0, new = v + C.h * (u - v) / c.lag; else, new = u; end
    w = w + C.h * (-((new - v) / C.h * cos(th) + C.g * sin(th)) / c.L - 0.03 * w); th = th + C.h * w;
    x = x + C.h * (v + new) / 2; v = new;
    if i > first, j = i - first; X(j) = x - x0; V(j) = v; Y(j) = c.L * sin(th); end
end
stop = find(abs(V) > 0.01, 1, 'last'); if isempty(stop), stop = 0; end
from = min(stop + 1, numel(X) - 200);
settle = @(band) C.h * max([0, find(abs(X + Y - X(end)) > band, 1, 'last')]);
r = [X(end), max(X), max(X) - X(end), stop * C.h, max(abs(Y(from:min(end, from + 349)))), settle(0.05), settle(0.10)];
end

function M = planner(L, back, C)
% Quadratic program over the next N steps, solved by operator splitting (ADMM).
A = [0 1 0 0; 0 0 0 0; 0 0 0 1; 0 0 -C.g/L -0.03]; B = [0; 1; 0; -1/L];
E = expm([A B; zeros(1, 5)] * C.dt); A = E(1:4, 1:4); B = E(1:4, 5);
N = C.N; F = zeros(4 * N, 4); G = zeros(4 * N, N); P = eye(4); g = zeros(4, N);
for i = 1:N
    g = A * g; g(:, i) = B; P = A * P;
    F(4*i-3:4*i, :) = P; G(4*i-3:4*i, :) = g;
end
if back, k = 4; low = -C.vMax; else, k = 300; low = 0; end    % weight on sway, lowest speed
q = repmat([1; 0.05; k * L^2; k * L^3 / C.g], N, 1); q(end-39:end) = 5 * q(end-39:end);
D = eye(N) - diag(ones(N - 1, 1), -1);
M.back = back; M.F = F; M.K = G' .* q'; M.C = [eye(N); G(2:4:end, :)];
M.rho = [8 * ones(N, 1); 30 * ones(N, 1)];
M.inv = inv(M.K * G + 0.3 * eye(N) + 0.3 * (D' * D) + M.C' * (M.rho .* M.C));
M.low = [-C.ramp * ones(N, 1); low * ones(N, 1)]; M.high = [C.ramp * ones(N, 1); C.vMax * ones(N, 1)];
M.z = zeros(2 * N, 1); M.y = M.z;
end

function [a, M] = plan(M, state, C)
N = C.N; f = M.F * state; free = [zeros(N, 1); f(2:4:end)]; q = M.K * f;
next = [2:N, N, N+2:2*N, 2*N]; M.z = M.z(next); M.y = M.y(next);     % start from the last plan
for k = 1:60
    c = M.C * (M.inv * (M.C' * (M.rho .* (M.z - M.y)) - q));
    M.z = max(M.low - free, min(M.high - free, c + M.y)); M.y = M.y + c - M.z;
end
a = max(-C.ramp, min(C.ramp, M.z(1)));
end

function v = toward(v, target, step), v = v + max(-step, min(step, target - v)); end
