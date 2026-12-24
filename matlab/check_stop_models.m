function check_stop_models()
% CHECK_STOP_MODELS  Checks both models against hand-calculable cases.
P = struct('g', 9.81, 'dt', 0.05, 'vMax', [0.5 0.4], 'scale', [1 1], 'ramp', 0.1, 'delay', 0, ...
    'lengthSum', 4, 'correction', 0, 'damping', 0.03, 'horizon', 30);
v = 0.5; full = ones(1, 280); brake = v^2 / (2 * P.ramp); len = 3;
half = pi * sqrt(len / P.g);
stop = @(u, on, Q) predict_stop(u, v, 1, 1, on, Q);

check('no sway control: v^2/(2a)', stop(full, false, P), brake, 0.02);
Q = P; Q.delay = 0.4;
check('delay adds v * delay', stop(full, false, Q) - stop(full, false, P), v * 0.4, 1e-6);
check('ZV shaping adds v * half period / 2', stop(full, true, P) - stop(full, false, P), v * half / 2, 1e-6);
check('mirrored command gives mirrored travel', stop(-full, true, P), -stop(full, true, P), 1e-9);
check('no command, no travel', predict_stop(0 * full, 0, 1, 1, true, P), 0, 1e-12);
Q = P; Q.correction = 0.5;
check('speed error is corrected', predict_stop(full, v + 0.1, 1, 1, true, Q) - stop(full, true, P), 0.05, 1e-6);

check('simple formula, sway control off', predict_stop_simple(v, 1, 1, 0, P), brake, 1e-9);
check('simple formula, sway control on', predict_stop_simple(v, 1, 1, 1, P), brake + v * half / 2, 1e-9);
B = struct('axis', 1, 'on', 1, 'hook', 1, 'v', 0.1, 'u', full);      % slow despite full request
check('blend falls back to the measured speed', run_stop_model(struct('kind', 'blend', 'q', [0 4 0], 'maxGap', 0.1), B, P), ...
    predict_stop_simple(0.1, 1, 1, 1, P), 1e-9);

stiff = [10 0 0 0 5]; soft = [2 -2 -1 0 1];
run_ = @(q, s) predict_stop_feedback(q, s*v, s*v, s*0.02, s*0.01, len, P);
check('stiff speed servo: v^2/(2a)', predict_stop_feedback(stiff, v, v, 0, 0, len, P), brake, 0.06);
check('feedback: mirrored state', run_(soft, -1), -run_(soft, 1), 1e-9);
check('feedback: at rest stays at rest', predict_stop_feedback(soft, 0, 0, 0, 0, len, P), 0, 1e-12);
fine = ode(soft, v, len, P);
check('feedback: agrees with ode45', run_(soft, 1), fine, 0.01);

% Zone: exact trolley prediction, load always 10 cm behind to 20 cm ahead.
n = 80; Q = P; Q.clip = 0.15; Q.margin = 0.2; Q.watch = 3.6; Q.horizon = 16; Q.delay = 0.1; Q.correction = 0.5;
S = struct('group', 1 + mod((0:n-1)', 4), 'axis', 1 + mod(floor((0:n-1)' / 4), 2), 'on', ones(n, 1), ...
    'hook', 0.5 + mod((0:n-1)' * 0.37, 1), 'angle', zeros(n, 1), 'rate', zeros(n, 1));
S.u = repmat(0.2 + 0.8 * mod((0:n-1)' * 0.61, 1), 1, 280);
S.v = S.u(:, end) .* reshape(P.vMax(S.axis), [], 1);
S.d = predict_stop(S.u, S.v, S.hook, S.axis, true, Q);
S.low = S.d - 0.1; S.high = S.d + 0.2; S.watched = repmat(7, n, 1);
S.high(1) = S.d(1) + 5; S.watched(1) = 1;       % watched too briefly: must be ignored
m = fit_stop_model(S, Q);
[~, w, uncertain] = stop_zone(m, S, Q);
check('zone: farthest side of the load', w(1), 0.2, 0.005);
Z = S; Z.size = repmat(1.2, n, 1);
[~, wide] = stop_zone(m, Z, Q);
check('zone: half the load size is added', wide(1) - w(1), 0.6, 1e-9);
check('zone: normal stops are not flagged', sum(uncertain), 0, 0);
S.v(3) = 0;                                     % full request but standing still
[~, ~, uncertain] = stop_zone(m, S, Q);
check('zone: crane not following is flagged', sum(uncertain), 1, 0);
end

function x = ode(q, v, len, P)           % same crane, independent solver
vc = @(t) max(0, v - P.ramp * t); wn = sqrt(P.g / len);
acc = @(t, y) -(q(1) * (y(2) - vc(t)) + q(2) * P.g * y(3) + q(3) * P.g / wn * y(4));
f = @(t, y) [y(2); acc(t, y); y(4); -(acc(t, y) * cos(y(3)) + P.g * sin(y(3))) / len - P.damping * y(4)];
[~, y] = ode45(f, [0 P.horizon], [0 v 0.02 0.01], odeset('RelTol', 1e-8, 'AbsTol', 1e-9, 'MaxStep', 0.05));
x = y(end, 1);
end

function check(name, got, want, tol)
word = 'PASS'; if abs(got - want) > tol, word = 'FAIL'; end
fprintf('%s  %-42s got %8.4f  expected %8.4f m\n', word, name, got, want);
end
