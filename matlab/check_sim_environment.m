function out = check_sim_environment()
% CHECK_SIM_ENVIRONMENT  Is the simulated crane of STOP_STRATEGY_TEST like a real one?
%   The logged button presses of 314 real stops drive the same crane equations.
%   Travel, time until the last motion, remaining sway and the share of stops with a
%   short reversal are compared with the measured ones.
%   ilmatar_stops.csv, ilmatar_sway.csv: real crane, zenodo.org/records/6907569;
%   the second is made by analysis/sway_control_law.py (sensor noise filtered out).

M = dlmread('ilmatar_stops.csv', ',', 1, 0); W = dlmread('ilmatar_sway.csv', ',', 1, 0); %#ok<DLMRD>
base = struct('top', [0.54 0.54], 'delay', 0.15, 'lag', 0.10, 'believed', 1, 'k', [0 0], 'active', [7.0 5.85]);
sets = {'first version', base};
s = base; s.top = [0.54 0.43]; s.delay = 0; s.lag = 0.05; sets(end+1, :) = {'+ measured speeds, delays', s};
s.believed = 0.7;                                         sets(end+1, :) = {'+ shaper rope length x 0.7', s};
s.k = [0.30 0.265];                                       sets(end+1, :) = {'+ feedback on the sway', s};

for on = [1 0]
    r = M(:, 3) == on; R = M(r, :); real_ = W(r, :); seen = real_(:, 1) >= 0;
    fprintf('\nSway control %d: %d real stops, %d of them watched long enough. Median / 95 %%\n', on, sum(r), sum(seen));
    fprintf('  %-28s %17s %15s %15s %9s\n', '', 'travel error, cm', 'last motion, s', 'sway left, cm', 'reverses');
    show('measured', [], real_(seen, 1), real_(seen, 2), real_(seen, 3));
    for k = 1:size(sets, 1)
        if ~on && k > 2, break, end
        [travel, time, left, back] = replay(R, on, sets{k, 2});
        show(sets{k, 1}, abs(travel - R(:, 8)), time(seen), left(seen), back(seen));
        out.(sprintf('on%d', on))(k) = struct('name', sets{k, 1}, 'travel', travel, 'time', time, 'sway', left);
    end
end

% Shaper rope length chosen on three load cycles, tested on the fourth
R = M(M(:, 3) == 1, :); shares = 0.5:0.1:1.1; e = zeros(size(R, 1), numel(shares)); held = e(:, 1);
for j = 1:numel(shares), s.believed = shares(j); e(:, j) = abs(replay(R, 1, s) - R(:, 8)); end
for c = unique(R(:, 1))'
    t = R(:, 1) == c; [~, j] = min(mean(min(e(~t, :), 0.15) .^ 1.3, 1)); held(t) = e(t, j);
    fprintf('cycle %d held out: rope length x %.1f\n', c, shares(j));
end
fprintf('Held-out travel error %.1f / %.1f cm, largest %.0f cm\n', 100 * median(held), 100 * q95(held), 100 * max(held));
end

function show(name, e, time, left, back)
if isempty(e), first = ''; else, first = sprintf('%.1f / %.1f', 100 * median(e), 100 * q95(e)); end
fprintf('  %-28s %17s %8.1f / %4.1f %8.1f / %4.1f %7.0f %%\n', name, first, ...
    median(time), q95(time), 100 * median(left), 100 * q95(left), 100 * mean(back));
end

function [travel, time, left, back] = replay(R, on, c)
g = 9.81; h = 0.01; ramp = 0.12; n = size(R, 1); U = R(:, 11:end); len = 4.46 - R(:, 5);
pick = @(a) reshape(a(R(:, 2)), n, 1); top = pick(c.top); k = pick(c.k); active = pick(c.active);
first = round(size(U, 2) * 0.05 / h); steps = first + round(18 / h);
half = round(pi * sqrt(len * c.believed / g) / h); wait = round(c.delay / h);
rp = zeros(n, steps + 1); sent = rp; X = zeros(n, steps - first); V = X; A = X;
x = zeros(n, 1); v = x; th = x; w = x; x0 = x; cmd = x; since = x + 99; row = (1:n)';
for i = 1:steps
    if i == first + 1, x0 = x; end
    if i <= first, target = U(:, min(size(U, 2), floor((i - 1) * h / 0.05) + 1)) .* top; else, target = zeros(n, 1); end
    since(target == 0) = since(target == 0) + h; since(target ~= 0) = 0;
    rp(:, i+1) = rp(:, i) + max(-ramp * h, min(ramp * h, target - rp(:, i)));
    if on
        shaped = (rp(:, i+1) + rp(sub2ind(size(rp), row, max(1, i + 1 - half)))) / 2;
        want = (since < active) .* k .* th .* sqrt(g * len);      % follow the load once the command is over
        slow = cmd + max(-ramp * h, min(ramp * h, want - cmd));
        cmd = shaped; idle = abs(shaped) < 1e-9; cmd(idle) = slow(idle);
    else
        cmd = rp(:, i+1);
    end
    sent(:, i+1) = cmd;
    new = v + h * (sent(:, max(1, i + 1 - wait)) - v) / c.lag;
    w = w + h * (-((new - v) / h .* cos(th) + g * sin(th)) ./ len - 0.02 * w); th = th + h * w;
    x = x + h * (v + new) / 2; v = new;
    if i > first, X(:, i-first) = x - x0; V(:, i-first) = v; A(:, i-first) = len .* hypot(th, w .* sqrt(len / g)); end
end
travel = X(:, end); back = max(-V .* sign(R(:, 4)), [], 2) > 0.01; time = zeros(n, 1); left = time;
for i = 1:n
    s = find(abs(V(i, :)) > 0.0005, 1, 'last'); if isempty(s), s = 0; end
    time(i) = s * h; left(i) = A(i, min(s + 1, size(A, 2)));
end
end

function x = q95(e), a = sort(abs(e)); x = a(ceil(0.95 * numel(a))); end
