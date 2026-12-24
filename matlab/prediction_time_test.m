function prediction_time_test()
% PREDICTION_TIME_TEST  Calculation time of one stop prediction, per model.
%   One stop at a time, as on a crane. Compare with the log period of 300 ms.

P = struct('g', 9.81, 'dt', 0.05, 'vMax', [0.574 0.427], 'scale', [0.939 1.012], 'ramp', 0.12, ...
    'lengthSum', 4.4, 'damping', 0.03, 'horizon', 16, 'clip', 0.15, 'margin', 0.2, 'watch', 3.6);
M = dlmread('ilmatar_stops.csv', ',', 1, 0); M = M(M(:, 3) == 1, :); %#ok<DLMRD>
S = @(r) struct('group', M(r,1), 'axis', M(r,2), 'on', M(r,3), 'v', M(r,4), 'hook', M(r,5), ...
    'd', M(r,8), 'angle', M(r,9), 'rate', M(r,10), 'u', M(r,11:end));
kinds = {'simple', 'shaping', 'blend', 'feedback'};
fprintf('Calculation time of one prediction, ms (median / 95 %%)\n');
for k = 1:numel(kinds)
    if k == 1, m = struct('kind', 'simple'); else, m = fit_stop_model(S(1:size(M, 1)), P, kinds{k}); end
    t = zeros(500, 1);
    for i = -50:500                      % the first 51 calls only warm up
        one = S(mod(i + 50, size(M, 1)) + 1);
        c = tic; run_stop_model(m, one, P); e = toc(c);
        if i > 0, t(i) = e; end
    end
    t = 1000 * sort(t); fprintf('  %-9s %8.3f /%8.3f\n', kinds{k}, median(t), t(475));
end
end
