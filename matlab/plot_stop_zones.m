function plot_stop_zones(out)
% PLOT_STOP_ZONES  Measured load movement against the predicted zone, real crane.
%   out  result of COMBINED_STOP_TEST

figure('Name', 'Load stop zone', 'Color', 'w');
names = {'realOn', 'realOff'}; titles = {'Sway control on', 'Sway control off'};
for k = 1:2
    r = out.(names{k});
    i = find(r.scored); [~, order] = sort(r.zone(i)); i = i(order);
    x = (1:numel(i))'; z = 100 * r.zone(i);
    low = 100 * r.loadLow(i); high = 100 * r.loadHigh(i);
    inside = max(abs(low), abs(high)) <= z;
    subplot(1, 2, k); hold on
    fill([x; flipud(x)], [z; -flipud(z)], [0.80 0.88 0.97], 'EdgeColor', 'none');
    plot([x(inside) x(inside)]', [low(inside) high(inside)]', 'Color', [0.15 0.35 0.65]);
    plot([x(~inside) x(~inside)]', [low(~inside) high(~inside)]', 'Color', [0.80 0.20 0.10], 'LineWidth', 1.5);
    plot(x([1 end]), [0 0], 'k:');
    ylim([-80 80]); xlim([0 numel(i) + 1]); box on
    title(sprintf('%s: %d of %d inside', titles{k}, sum(inside), numel(i)));
    xlabel('Stop'); ylabel('Load position from predicted point, cm');
end
end
