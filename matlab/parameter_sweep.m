% PARAMETER_SWEEP  Varies one parameter at a time and lists the prediction error.
% Shows which figures of the real crane matter most. Takes about a minute.

cases = {
    'baseline',               struct()
    'ramp 0.15 m/s^2',        struct('ramp', 0.15)
    'ramp 0.40 m/s^2',        struct('ramp', 0.40)
    'delay 0.3 s',            struct('delay', 0.3)
    'rope error 5 %',         struct('ropeNoise', 0.05)
    'rope error 10 %',        struct('ropeNoise', 0.10)
    'speed noise 2 cm/s',     struct('speedNoise', 0.02)
    'load pushed every time', struct('kickShare', 1)
    'no pushes',              struct('kickShare', 0)
    'learn from 50 stops',    struct('nTrain', 50)
    };

rows = zeros(size(cases, 1), 4);
for i = 1:size(cases, 1)
    P = cases{i, 2};
    P.plot = false; P.nTest = 400; P.nBand = 200;
    evalc('r = stop_prediction_test(P);');   % hide the detailed output
    for k = 1:2
        kinds = {'feedback', 'shaper'};
        e = sort(abs(r.(kinds{k}).error(:, 3))) * 100;
        rows(i, 2*k-1:2*k) = [median(e), e(ceil(0.95 * end))];
    end
end

fprintf('\nError of the button-history predictor, cm\n');
fprintf('%-24s %18s %18s\n', '', 'feedback', 'input shaper');
fprintf('%-24s %9s %8s %9s %8s\n', 'Case', 'median', '95 %', 'median', '95 %');
for i = 1:size(cases, 1)
    fprintf('%-24s %9.1f %8.1f %9.1f %8.1f\n', cases{i, 1}, rows(i, :));
end
