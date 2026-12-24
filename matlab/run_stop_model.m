function [travel, mismatch] = run_stop_model(model, S, P)
% RUN_STOP_MODEL  Predicted travel after release with a model of FIT_STOP_MODEL.
%   mismatch  gap between measured and commanded speed (shaping only); above
%             model.limit the crane is not following the buttons.

mismatch = [];
switch model.kind
    case 'simple'
        travel = predict_stop_simple(S.v, S.hook, S.axis, S.on, P);
    case 'shaping'
        P.delay = model.q(1); P.lengthSum = model.q(2); P.correction = model.q(3);
        [travel, speed] = predict_stop(S.u, S.v, S.hook, S.axis, S.on(1) == 1, P);
        mismatch = abs(S.v - speed);
    case 'blend'
        % Mean of the two above. If they disagree more than usual, the crane does
        % not follow the buttons: use the one based on the measured speed.
        travel = predict_stop_simple(S.v, S.hook, S.axis, S.on, P);
        gap = run_stop_model(struct('kind', 'shaping', 'q', model.q), S, P) - travel;
        travel = travel + (abs(gap) <= model.maxGap) .* gap / 2;
    case {'feedback', 'feedback per axis'}
        travel = feedback(model, S, P);
end
end

function travel = feedback(model, S, P)
vc = zeros(size(S.v)); full = reshape(P.vMax(S.axis), [], 1);
for i = 2:size(S.u, 2)                   % speed command after the ramp
    vc = vc + max(-P.ramp * P.dt, min(P.ramp * P.dt, S.u(:, i) .* full - vc));
end
len = max(P.lengthSum - S.hook, 0.3);
travel = zeros(size(S.v));
for a = 1:2
    r = S.axis == a;
    if ~any(r), continue, end
    q = model.q(min(a, size(model.q, 1)), :);
    travel(r) = predict_stop_feedback(q, S.v(r), vc(r), S.angle(r), S.rate(r), len(r), P);
end
travel = travel .* reshape(P.scale(S.axis), [], 1);
end
