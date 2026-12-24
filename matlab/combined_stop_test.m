function out = combined_stop_test()
% COMBINED_STOP_TEST  Quality test of the combined stop prediction.
%   Each group of stops is predicted by a model learned from the other groups.
%   PLOT_STOP_ZONES(out) draws the load zones.
%   ilmatar_load.csv    measured load position after the same real stops
%   ilmatar_stops.csv   real crane (CC-BY 4.0, zenodo.org/records/6907569)
%   feedback_stops.csv  simulated crane with LQR feedback, noise included; made
%                       with the v1 simulator of the team's crane-sim repository

ilmatar = struct('g', 9.81, 'dt', 0.05, 'vMax', [0.574 0.427], 'scale', [0.939 1.012], ...
    'ramp', 0.12, 'lengthSum', 4.4, 'damping', 0.03, 'horizon', 16, 'clip', 0.15, 'margin', 0.2, 'watch', 3.6);   % watch: about one sway period, s
lqr = ilmatar; lqr.vMax = [40 20] / 60; lqr.scale = [1 1]; lqr.ramp = 0.25;
lqr.lengthSum = 0; lqr.horizon = 30; lqr.clip = 0.5;

real_ = readStops('ilmatar_stops.csv');
L = dlmread('ilmatar_load.csv', ',', 1, 0); %#ok<DLMRD>
assert(isequal(L(:,1), real_.group), 'ilmatar_load.csv does not match ilmatar_stops.csv');
real_.low = L(:,2); real_.high = L(:,3); real_.watched = L(:,4);
out.realOn = evaluate('Real crane, sway control on', pick(real_, real_.on == 1), ilmatar);
out.realOff = evaluate('Real crane, sway control off', pick(real_, real_.on == 0), ilmatar);
out.feedback = evaluate('Simulated crane with feedback', readStops('feedback_stops.csv'), lqr);
end

function r = evaluate(name, S, P)
n = numel(S.d); e = zeros(n, 1); simple = e; flagged = false(n, 1); band = e; zone = e; center = e;
fprintf('\n%s: %d stops, travel median %.1f cm, max %.0f cm\n', name, n, 100*median(abs(S.d)), 100*max(abs(S.d)));
for k = unique(S.group)'
    t = S.group == k; test = pick(S, t);
    m = fit_stop_model(pick(S, ~t), P);
    [center(t), zone(t), flagged(t)] = stop_zone(m, test, P);
    e(t) = test.d - center(t); band(t) = m.band;
    simple(t) = test.d - run_stop_model(struct('kind', 'simple'), test, P);
    fprintf('  group %d: scores%s -> %s\n', k, sprintf(' %5.2f', 1000 * m.score), m.kind);
end
fprintf('  %-32s %4s %7s %7s %7s\n', 'Error, cm', 'n', 'median', '95 %', 'max');
report('simple formula alone', simple);
report('combined', e);
report('combined, not flagged', e(~flagged));
report('  of these, travel over 30 cm', e(~flagged & abs(S.d) > 0.3));
fprintf('  95 %% band +-%.1f cm covers %.0f %% of the unflagged stops\n', ...
    100 * median(band), 100 * mean(abs(e(~flagged)) <= band(~flagged)));
r = struct('error', e, 'simple', simple, 'flagged', flagged, 'band', band, 'travel', S.d);
if ~isfield(S, 'low'), return, end

r.loadLow = S.low - center; r.loadHigh = S.high - center; r.zone = zone;
r.scored = ~flagged & S.watched >= P.watch;
far = max(abs(r.loadLow), abs(r.loadHigh)); swing = (S.high - S.low) / 2;
len = max(P.lengthSum - S.hook, 0.3);
report('load: farthest from prediction', far(r.scored));
report('load: remaining sway', swing(r.scored));
fprintf('  load zone +-%.0f cm holds the load in %.0f %% of %d stops; sway is %.0f per mille of rope length\n', ...
    100 * mean(zone(r.scored)), 100 * mean(far(r.scored) <= zone(r.scored)), sum(r.scored), ...
    1000 * median(swing(r.scored) ./ len(r.scored)));
end

function S = readStops(file)
M = dlmread(file, ',', 1, 0); %#ok<DLMRD>
S = struct('group', M(:,1), 'axis', M(:,2), 'on', M(:,3), 'v', M(:,4), 'hook', M(:,5), ...
    'd', M(:,8), 'angle', M(:,9), 'rate', M(:,10), 'u', M(:,11:end));
end

function T = pick(S, rows)
T = S;
for f = fieldnames(S)', T.(f{1}) = S.(f{1})(rows, :); end
end

function report(name, e)
if isempty(e), return, end
a = 100 * sort(abs(e));
fprintf('  %-32s %4d %7.1f %7.1f %7.1f\n', name, numel(a), median(a), a(ceil(0.95 * numel(a))), a(end));
end
