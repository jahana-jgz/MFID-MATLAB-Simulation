%% MFID_TRANSIENT  Transient and steady-state response of all three modes
%
% Switching simulation (mfid_simulate.m) with battery loads and the PI
% current loop:
%   0 - 5 ms   : soft start, reference ramps to 50 % of Iref
%   10 ms      : step of the current reference from 50 % to 100 %
%   16 - 20 ms : steady state at 100 %
% Transient metrics (on the 10 ms step): rise time 10-90 %, settling time
% (2 % band), overshoot, peak current, phase-shift change.
% Steady-state metrics (last 4 ms): steady-state error, current and voltage
% ripple, efficiency, phase shift.
%
% Runtime: about 30-60 s per mode in MATLAB.

clear; close all; clc;
P0 = mfid_params();
P0.loadType = 'battery';
P0.tStop    = 20e-3;
P0.refStep  = [10e-3, 0.5];          % [time of step, reference fraction before it]
modes = {'G2V', 'V2G', 'LDC'};
names.G2V = {'24 V battery', '48 V HVB'};
names.V2G = {'48 V HVB', '24 V battery'};
names.LDC = {'48 V HVB', '12 V LPB'};
Ts = P0.Ts;  tst = P0.refStep(1);

TR = struct();
for m = 1:3
    mode = modes{m};
    fprintf('Simulating %s ... ', mode); tic;
    R = mfid_simulate(mode, P0);
    fprintf('done (%.0f s)\n', toc);
    t = R.per.t;  y = R.per.Iload;  r = R.per.ref;  ph = R.per.phi;  vo = R.per.Vo;

    %% transient metrics on the reference step
    y1 = mean(y(t > tst - 1e-3 & t <= tst));         % before the step
    y2 = mean(y(t > 16e-3));                         % final value
    dY = y2 - y1;
    k  = find(t > tst);
    tt = t(k) - tst;  yy = y(k);
    i10 = find(yy >= y1 + 0.1*dY, 1);  i90 = find(yy >= y1 + 0.9*dY, 1);
    trise = tt(i90) - tt(i10);
    out = abs(yy - y2) > 0.02*abs(dY);
    ilast = find(out, 1, 'last');
    if isempty(ilast), tset = 0; else, tset = tt(min(ilast + 1, numel(tt))); end
    os = max(0, (max(yy) - y2)/dY*100);

    %% steady-state metrics (last 4 ms)
    ss  = t > 16e-3;
    Iref = r(end);
    ess = (y2 - Iref)/Iref*100;
    sl  = R.log.t > 16e-3;
    vr  = max(R.log.Vo(sl)) - min(R.log.Vo(sl));      % battery-terminal voltage ripple
    ir  = max(y(ss)) - min(y(ss));                    % ripple of the period-average current
    eff = mean(R.per.Vo(ss).*y(ss)) / mean(R.Vin*R.per.Iin(ss))*100;

    TR.(mode) = struct('Iref', Iref, 'y1', y1, 'y2', y2, 'trise', trise, 'tset', tset, 'os', os, ...
                       'ess', ess, 'vr', vr, 'ir', ir, 'eff', eff, 'phi1', mean(ph(t > tst - 1e-3 & t <= tst)), ...
                       'phi2', mean(ph(ss)), 'Vo', mean(vo(ss)), ...
                       't', t, 'y', y, 'r', r, 'phi', ph);

    %% figure
    nm = names.(mode);
    fig = figure('Name', ['Transient - ' mode], 'Color', 'w', 'Position', [60 60 1150 820]);
    subplot(3,2,[1 2]);
    plot(t*1e3, y, 'b', 'LineWidth', 1.4); hold on;
    plot(t*1e3, r, 'r--', 'LineWidth', 1.2); grid on;
    xlabel('Time (ms)'); ylabel('Charging current (A)');
    title(sprintf('%s: %s charges %s - start-up (0-5 ms), reference step 50 %% \\rightarrow 100 %% at 10 ms, steady state', ...
          mode, nm{1}, nm{2}));
    legend('battery current (switching-period average)', 'reference', 'Location', 'southeast');

    subplot(3,2,3);
    sel = t > tst - 0.3e-3 & t < tst + 2e-3;
    plot((t(sel) - tst)*1e3, y(sel), 'b.-', 'LineWidth', 1.2); hold on;
    plot((t(sel) - tst)*1e3, r(sel), 'r--');
    plot([0 2], (y2 + 0.02*dY)*[1 1], 'k:', [0 2], (y2 - 0.02*dY)*[1 1], 'k:');
    grid on; xlabel('Time after the step (ms)'); ylabel('Current (A)');
    title(sprintf('Step: rise %.0f \\mus, settling %.0f \\mus, overshoot %.1f %%', trise*1e6, tset*1e6, os));

    subplot(3,2,4);
    plot(t*1e3, ph, 'm', 'LineWidth', 1.3); grid on;
    xlabel('Time (ms)'); ylabel('Phase shift \phi');
    title(sprintf('Controller output: \\phi = %.3f \\rightarrow %.3f', TR.(mode).phi1, TR.(mode).phi2));

    subplot(3,2,5);
    plot(R.log.t*1e3, R.log.Vo, 'Color', [0 0.45 0.75]); grid on;
    xlabel('Time (ms)'); ylabel('Battery voltage (V)');
    title(sprintf('Charged battery voltage: %.2f V (ripple %.3f V p-p)', TR.(mode).Vo, vr));

    subplot(3,2,6);
    tc = (R.cap.t - R.cap.t(1))*1e6;
    plot(tc, R.cap.isrc, 'b', 'LineWidth', 1.3); grid on;
    xlabel('Time (\mus)'); ylabel('Winding current (A)');
    title(sprintf('Steady state: error %.2f %%, efficiency %.1f %%', ess, eff));
    print(fig, ['MFID_Transient_' mode '.png'], '-dpng', '-r130');
end

fprintf('\n%-5s %7s %8s %9s %10s %9s %9s %9s %10s %7s\n', 'Mode', 'Iref', 'I final', 'rise(us)', 'settle(us)', ...
        'OS (%)', 'ess (%)', 'Vrip (V)', 'phi 50->100', 'eff %');
for m = 1:3
    B = TR.(modes{m});
    fprintf('%-5s %7.2f %8.3f %9.0f %10.0f %9.1f %9.2f %9.3f %5.3f->%5.3f %6.1f\n', modes{m}, B.Iref, B.y2, ...
            B.trise*1e6, B.tset*1e6, B.os, B.ess, B.vr, B.phi1, B.phi2, B.eff);
end
save('-v7', 'mfid_transient_results.mat', 'TR');
fprintf('Figures saved: MFID_Transient_<mode>.png\n');
