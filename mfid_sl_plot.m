function R = mfid_sl_plot(Lg, S)
% MFID_SL_PLOT  Results and figure for one Simulink run.
% Lg columns: [t VH VX IHV Igrid ILPB ip iLr iM2 phi g1..g8 SOC24 SOC12 SOC48]
% To Workspace may save the column signal as a 25x1xN array: make it N x 25
if ndims(Lg) == 3, Lg = reshape(Lg, size(Lg,1)*size(Lg,2), size(Lg,3)).'; end
if size(Lg,1) < size(Lg,2), Lg = Lg.'; end   % make it N x (21 or 25)
% ---- check the logged data before using it ----
fprintf('\n  log: %d samples x %d signals, t = %.4g ... %.4g s, NaN values: %d\n', ...
        size(Lg,1), size(Lg,2), Lg(1,1), Lg(end,1), nnz(isnan(Lg)));
if size(Lg,2) < 21 || Lg(end,1) <= 0
    warning('mfid_log looks wrong (too few signals or the run stopped at t = 0). Check the Diagnostic Viewer.');
end
t = Lg(:,1); VH = Lg(:,2); VX = Lg(:,3); IHV = Lg(:,4); Ig = Lg(:,5);
ILPB = Lg(:,6); ip = Lg(:,7); iLr = Lg(:,8); iM2 = Lg(:,9); phi = Lg(:,10);
g = Lg(:,11:18);
soc = Lg(:,19:21);

switch S.MODE
    case 1  % G2V
        Vin = VX;  Iin = -Ig;  Vo = VH;  Io = IHV;  iw = iLr;  gs = g(:,1:4);
        nm = {'12 V grid battery', '24 V HVB'};  isrc = 1; idst = 3;
    case 2  % V2G
        Vin = VH;  Iin = -IHV; Vo = VX;  Io = Ig;   iw = iM2;  gs = g(:,5:8);
        nm = {'24 V HVB', '12 V grid battery'};  isrc = 3; idst = 1;
    otherwise  % LDC
        Vin = VH;  Iin = -IHV; Vo = VX;  Io = ILPB; iw = iLr;  gs = g(:,5:8);
        nm = {'24 V HVB', '6 V LPB'};  isrc = 3; idst = 2;
end

w  = max(1, round(S.Ts/S.dtsim));             % samples in one switching period
Iin_avg = movmean(Iin, w);  Io_avg = movmean(Io, w);

sel = t > 0.8*t(end);
R.mode = S.mode_name;
R.Vin  = mean(Vin(sel));  R.Vo = mean(Vo(sel));
R.Io   = mean(Io(sel));   R.Iin = mean(Iin(sel));
R.Pout = mean(Vo(sel).*Io(sel));
R.Pin  = mean(Vin(sel).*Iin(sel));
R.eff  = 100*R.Pout/R.Pin;
R.phi  = mean(phi(sel));
R.Iref = S.Iref;
R.SOCsrc = soc([1 end], isrc);  R.SOCdst = soc([1 end], idst);

% last 3 switching periods for the zoomed plots
z = t >= t(end) - 3*S.Ts;
tz = (t(z) - t(find(z, 1)))*1e6;

figure('Name', ['MFID Simulink - ' S.mode_name], 'Color', 'w', 'Position', [60 60 1150 820]);
subplot(3,2,1); plot(t*1e3, Vin, 'LineWidth', 1.3); grid on;
xlabel('Time (ms)'); ylabel('V_{in} (V)');
title(sprintf('Source: %s (SOC %.6f%% -> %.6f%%)', nm{1}, 100*R.SOCsrc(1), 100*R.SOCsrc(2)));

subplot(3,2,2); plot(t*1e3, Iin, 'Color', [0.6 0.8 0.6]); hold on;
plot(t*1e3, Iin_avg, 'k', 'LineWidth', 1.3); grid on;
xlabel('Time (ms)'); ylabel('I_{in} (A)'); title('Input current (raw and 1-period average)');

subplot(3,2,3); plot(t*1e3, Vo, 'LineWidth', 1.3); grid on; xlabel('Time (ms)'); ylabel('V_{out} (V)');
title(sprintf('Charged battery: %s, %.2f V (SOC %.6f%% -> %.6f%%)', nm{2}, R.Vo, 100*R.SOCdst(1), 100*R.SOCdst(2)));

subplot(3,2,4); plot(t*1e3, Io_avg, 'LineWidth', 1.3); hold on;
plot(t*1e3, S.Iref*ones(size(t)), 'r--');
grid on; xlabel('Time (ms)'); ylabel('I_{out} (A)');
title(sprintf('Charging current (avg): %.2f A, ref %.2f A', R.Io, S.Iref));

subplot(3,2,5);
gz = gs(z,:);
plot(tz, gz(:,1)*15+54, 'b', tz, gz(:,2)*15+36, 'r', tz, gz(:,3)*15+18, 'b', tz, gz(:,4)*15, 'r', 'LineWidth', 1.2);
set(gca, 'YTick', [7 25 43 61], 'YTickLabel', {'leg B low','leg B high','leg A low','leg A high'});
ylim([-5 75]); grid on; xlabel('Time (\mus)');
title(sprintf('Active-bridge gate signals (phase shift %.2f)', R.phi));

subplot(3,2,6);
plot(tz, ip(z), 'LineWidth', 1.3); hold on; plot(tz, iw(z), 'LineWidth', 1.1); grid on;
legend('i_p (24 V winding)', 'i (LV winding)', 'Location', 'best');
xlabel('Time (\mus)'); ylabel('Current (A)'); title('Transformer currents');

annotation('textbox', [0 0.955 1 0.045], 'String', ...
    sprintf('MFID Simulink - %s mode  |  P_{out} = %.1f W, \\eta = %.1f %%', S.mode_name, R.Pout, R.eff), ...
    'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 11);
end
