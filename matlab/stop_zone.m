function [center, halfWidth, uncertain] = stop_zone(model, S, P)
% STOP_ZONE  Where to draw the load's stop zone for the operator.
%   center     predicted travel of the trolley after release, m
%   halfWidth  the load stays within center +- halfWidth after the stop in about
%              95 % of cases (trolley error and remaining sway together), m
%              With S.size (load size along the axis, m) the zone holds the
%              whole load; without it, only the load's centre.
%   uncertain  true if the crane is not following the buttons: do not show a zone
%   model comes from FIT_STOP_MODEL, trained on stops with measured rope angle.

center = run_stop_model(model, S, P);
[~, mismatch] = run_stop_model(struct('kind', 'shaping', 'q', model.shaping), S, P);
uncertain = mismatch > model.limit;
halfWidth = repmat(model.zone, size(center));
if isfield(S, 'size'), halfWidth = halfWidth + S.size / 2; end
end
