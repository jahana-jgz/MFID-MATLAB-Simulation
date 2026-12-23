function R = mfid_auto_plot(Lg, La, S)
% MFID_AUTO_PLOT  Timeline of the automatic-mode run.
%   Lg : mfid_log  [t VH VX IHV Igrid ILPB ip iLr iM2 phi g1..g8 SOC24 SOC12 SOC48 Vds x4]
%   La : auto_log  [t ign plug v2g MODE EN Iref state wanted active Ma Mapre Mb Mbpre M1 M2 M3]
Lg = fixlog(Lg);  La = fixlog(La);
t  = Lg(:,1);  tm = t*1e3;
ta = La(:,1)*1e3;
scen = La(:,2:4);  MODE = La(:,5);  Iref = La(:,7);  st = La(:,8);  rel = La(:,11:17);

w = max(1, round(S.Ts/S.dtsim));              % 1 switching period
IHV = movmean(Lg(:,4), w);  Ig = movmean(Lg(:,5), w);  IL = movmean(Lg(:,6), w);

col = {[1 1 1], [0.85 0.95 0.85], [1 0.92 0.8], [0.85 0.9 1]};   % IDLE G2V V2G LDC
names = {'IDLE', 'G2V', 'V2G', 'LDC'};
figure('Color', 'w', 'Position', [30 30 1250 950]);
ax = gobjects(6,1);
for k = 1:6
    ax(k) = subplot(6, 1, k); hold on; grid on;
end
% background colour = active mode
ch = [1; find(diff(MODE) ~= 0) + 1; numel(MODE)];
for k = 1:6
    yl = [-1 1];
    for j = 1:numel(ch)-1
        m = MODE(ch(j));
        patch(ax(k), ta([ch(j) ch(j+1) ch(j+1) ch(j)]), [-1e3 -1e3 1e3 1e3], col{m+1}, ...
              'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end

stairs(ax(1), ta, scen(:,1) + 4, 'k', 'LineWidth', 1.5);
stairs(ax(1), ta, scen(:,2) + 2, 'b', 'LineWidth', 1.5);
stairs(ax(1), ta, scen(:,3), 'r', 'LineWidth', 1.5);
set(ax(1), 'YTick', [0.5 2.5 4.5], 'YTickLabel', {'V2G request', 'plug-in', 'ignition'}, 'YLim', [-0.5 5.5]);
title(ax(1), 'Vehicle scenario (inputs to the mode manager)');

stairs(ax(2), ta, st, 'k', 'LineWidth', 1.4);
set(ax(2), 'YTick', 0:6, 'YTickLabel', {'idle','run','ramp dn','stop','open','prechg','close'}, 'YLim', [-0.5 6.5]);
for j = 1:numel(ch)-1
    m = MODE(ch(j));
    if m > 0
        text(ax(2), mean(ta([ch(j) ch(j+1)])), 5.5, names{m+1}, 'FontWeight', 'bold', ...
             'HorizontalAlignment', 'center', 'FontSize', 11);
    end
end
title(ax(2), 'Mode manager state (background colour = active mode)');

rn = {'M(a)', 'M(a) pre', 'M(b)', 'M(b) pre', 'M1', 'M2', 'M3'};
for q = 1:7
    stairs(ax(3), ta, 0.8*rel(:,q) + (7 - q), 'LineWidth', 1.3);
end
set(ax(3), 'YTick', (0:6) + 0.4, 'YTickLabel', fliplr(rn), 'YLim', [-0.3 7]);
title(ax(3), 'Relay commands (high = closed)');

plot(ax(4), tm, IL, 'b', tm, Ig, 'r', tm, IHV, 'Color', [0 0.55 0], 'LineWidth', 1.2);
stairs(ax(4), ta, Iref, 'k--');
ylabel(ax(4), 'A'); legend(ax(4), 'I_{12V LPB}', 'I_{24V grid}', 'I_{48V HVB}', 'I_{ref}', 'Location', 'eastoutside');
title(ax(4), 'Battery currents (1-period average, + = charging)');

plot(ax(5), tm, Lg(:,3), 'm', tm, Lg(:,2), 'Color', [0 0.55 0], 'LineWidth', 1.2);
ylabel(ax(5), 'V'); legend(ax(5), 'V_X (24 V / 12 V side)', 'V_H (48 V HVB)', 'Location', 'eastoutside');
title(ax(5), 'Voltages');

plot(ax(6), tm, Lg(:,10), 'k', 'LineWidth', 1.2); ylabel(ax(6), '\phi'); ylim(ax(6), [-0.05 1]);
xlabel(ax(6), 'Time (ms)'); title(ax(6), 'Phase shift from the PI controller');
linkaxes(ax, 'x'); xlim(ax(1), [0 ta(end)]);
for k = [4 5 6], ylim(ax(k), 'auto'); end
sgtitle('MFID - automatic mode changing: LDC \rightarrow G2V \rightarrow V2G \rightarrow LDC', 'FontWeight', 'bold');

% ---- table of events and results ----
fprintf('\n%8s  %-10s %-8s\n', 't (ms)', 'state', 'mode');
sn = {'IDLE','RUN','RAMP DOWN','STOP','OPEN','PRECHARGE','CLOSE'};
ks = [1; find(diff(st) ~= 0) + 1];
for k = ks'
    fprintf('%8.3f  %-10s %-8s\n', ta(k), sn{st(k)+1}, names{MODE(k)+1});
end
R = struct();
fprintf('\nSteady state at the end of each mode (last 1 ms before the changeover):\n');
for j = 1:numel(ch)-1
    m = MODE(ch(j));  if m == 0, continue; end
    te = ta(ch(j+1)) - 0.6;  sel = tm > te - 1 & tm < te;
    Ic = [IHV(sel), Ig(sel), IL(sel)];
    Ich = mean(Ic(:, m));
    fprintf('  %s (%.1f-%.1f ms): charging current %.3f A (ref %.3f A), phi %.3f\n', names{m+1}, ...
            ta(ch(j)), ta(ch(j+1)), Ich, S.AUTO(m), mean(Lg(sel,10)));
    R.(sprintf('%s_%d', names{m+1}, j)) = Ich;
end
end

function L = fixlog(L)
if ndims(L) == 3, L = reshape(L, size(L,1)*size(L,2), size(L,3)).'; end
if size(L,1) < size(L,2), L = L.'; end
end
