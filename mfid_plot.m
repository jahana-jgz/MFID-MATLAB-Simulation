function fig = mfid_plot(R, P)
% MFID_PLOT  Plots one mode's results in the same order as the slides:
% input voltage, input current, output voltage, output current, gate
% signals and transformer current.
lg = R.log; cp = R.cap; pp = R.per;
tm  = lg.t*1e3;                     % ms
tc  = (cp.t - cp.t(1))*1e6;         % us

names.G2V = {'24 V DC link','48 V HVB'};
names.V2G = {'48 V HVB','24 V DC link'};
names.LDC = {'48 V HVB','12 V LPB'};
nm = names.(R.mode);
if R.isBat
    nb.G2V = {'24 V battery','48 V HVB'}; nb.V2G = {'48 V HVB','24 V battery'}; nb.LDC = {'48 V HVB','12 V LPB'};
    nm = nb.(R.mode);
end

fig = figure('Name', ['MFID ' R.mode ' mode'], 'Color', 'w', 'Position', [60 60 1150 820]);

subplot(3,2,1);
plot(tm, lg.Vin, 'LineWidth', 1.4); grid on;
ylim([0 1.25*max(lg.Vin)]); xlabel('Time (ms)'); ylabel('V_{in} (V)');
title(['Input voltage (' nm{1} ')']);

subplot(3,2,2);
plot(tm, lg.Iin, 'Color', [0.6 0.8 0.6]); hold on;
plot(pp.t*1e3, pp.Iin, 'k', 'LineWidth', 1.4); grid on;
xlabel('Time (ms)'); ylabel('I_{in} (A)');
title('Input current (raw and switching-period average)');

subplot(3,2,3);
plot(tm, lg.Vo, 'LineWidth', 1.4); hold on;
if ~R.isBat, plot(tm, R.Vref*ones(size(tm)), 'r--'); end
grid on;
xlabel('Time (ms)'); ylabel('V_{out} (V)');
title(sprintf('Output voltage (%s): %.2f V', nm{2}, R.Vo));

subplot(3,2,4);
plot(pp.t*1e3, pp.Iload, 'LineWidth', 1.4); hold on;
if R.isBat
    plot(pp.t*1e3, R.Iref*ones(size(pp.t)), 'r--');
    title(sprintf('Battery charging current (avg): %.2f A, ref %.2f A', R.Iload, R.Iref));
else
    title(sprintf('Output (load) current (avg): %.2f A', R.Iload));
end
grid on; xlabel('Time (ms)'); ylabel('I_{out} (A)');

subplot(3,2,5);
g = cp.g;
plot(tc, g(:,1)*15 + 54, 'b', tc, g(:,2)*15 + 36, 'r', ...
     tc, g(:,3)*15 + 18, 'b', tc, g(:,4)*15, 'r', 'LineWidth', 1.2);
set(gca, 'YTick', [7 25 43 61], 'YTickLabel', {'leg B low','leg B high','leg A low','leg A high'});
grid on; xlabel('Time (\mus)'); ylim([-5 75]);
title(sprintf('Active-bridge gate signals (phase shift %.2f, t_d = %.0f ns)', R.phi, P.td*1e9));

subplot(3,2,6);
[ax, h1, h2] = plotyy(tc, cp.isrc, tc, cp.vs);
set(h1, 'LineWidth', 1.4); set(h2, 'LineWidth', 0.8);
ylabel(ax(1), 'i_{source winding} (A)'); ylabel(ax(2), 'v_{bridge} (V)');
grid on; xlabel('Time (\mus)');
title('Transformer current and bridge voltage');

annotation('textbox', [0 0.955 1 0.045], 'String', ...
    sprintf('MFID %s mode  |  %s  |  P_{out} = %.1f W, \\eta = %.1f %% (conduction losses only), ripple = %.2f V', ...
    R.mode, R.desc, R.Pout, R.eff, R.ripple), ...
    'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 11);
end
