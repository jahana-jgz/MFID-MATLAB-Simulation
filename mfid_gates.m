%% MFID_GATES  The 8 gate pulses S1-S8 in each mode
% Uses mfid_ctrl_fcn.m - the same code that runs inside the Simulink
% "Controller + gates" block - with the phase shift held at the steady-state
% value of each mode (from mfid_bode_results.mat if it exists).
% Plots 3 switching periods of all eight gates plus a zoom on the dead time.

clear; close all; clc;
names = {'G2V', 'V2G', 'LDC'};
phi_ss = [0.435, 0.402, 0.726];          % steady-state phase shift at 100 W (battery loads)
if exist('mfid_bode_results.mat', 'file')
    s = load('mfid_bode_results.mat');
    phi_ss = [s.BR.G2V.phi0, s.BR.V2G.phi0, s.BR.LDC.phi0];
end
role = {{'switched', 'switched', 'switched', 'switched', 'diode', 'diode', 'diode', 'diode'}, ...
        {'unused', 'unused', 'diode', 'diode', 'switched', 'switched', 'switched', 'switched'}, ...
        {'diode', 'diode', 'unused', 'unused', 'switched', 'switched', 'switched', 'switched'}};
txt.diode  = 'gate 0 V - body diode rectifies';
txt.unused = 'gate 0 V - unused (relay open)';

for MODE = 1:3
    S = mfid_sim_setup(MODE);
    prm = S.CTRL;
    prm(5) = 0; prm(6) = 0;                  % Kp = Ki = 0
    prm(7) = phi_ss(MODE); prm(8) = phi_ss(MODE);   % hold phi constant
    clear mfid_ctrl_fcn                      % reset the persistent controller state
    dt = 5e-9;  t = (0:dt:3*S.Ts)';
    G = zeros(numel(t), 8);
    for i = 1:numel(t)
        G(i, :) = mfid_ctrl_fcn(t(i), [0;0;0;0;0], prm)';
    end
    G = 15*G;                                % gate-drive voltage (0 / 15 V)

    fig = figure('Name', ['Gate pulses - ' names{MODE}], 'Color', 'w', 'Position', [60 60 1150 820]);
    for k = 1:8
        subplot(8, 4, (k-1)*4 + (1:3));
        r = role{MODE}{k};
        if strcmp(r, 'switched')
            c = [0.12 0.37 0.66]; if mod(k, 2) == 0, c = [0.70 0.15 0.12]; end
        else
            c = [0.6 0.6 0.6];
        end
        plot(t*1e6, G(:, k), 'Color', c, 'LineWidth', 1.4); grid on;
        ylim([-3 19]); set(gca, 'YTick', [0 15], 'FontSize', 7);
        ylabel(sprintf('S%d', k), 'FontWeight', 'bold', 'Rotation', 0, 'HorizontalAlignment', 'right');
        if ~strcmp(r, 'switched')
            text(15, 8, txt.(r), 'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', [0.35 0.35 0.35]);
        end
        if k == 1
            title(sprintf('%s mode - gate voltages of S1-S8 (V), phase shift \\phi = %.3f, f_s = 100 kHz', ...
                  names{MODE}, phi_ss(MODE)));
        end
        if k < 8, set(gca, 'XTickLabel', []); else, xlabel('Time (\mus)'); end
    end
    % dead-time zoom on leg A at t = Ts/2
    if MODE == 1, ia = [1 2]; else, ia = [5 6]; end
    subplot(8, 4, [8 12 16]);
    sel = t >= 4.85e-6 & t <= 5.25e-6;
    plot(t(sel)*1e6, G(sel, ia(1)), 'Color', [0.12 0.37 0.66], 'LineWidth', 1.6); hold on;
    plot(t(sel)*1e6, G(sel, ia(2)) + 0.4, 'Color', [0.70 0.15 0.12], 'LineWidth', 1.6, 'LineStyle', '--');
    grid on; ylim([-3 19]); set(gca, 'FontSize', 7);
    legend(sprintf('S%d (off at 5.0 \\mus)', ia(1)), sprintf('S%d (on at 5.1 \\mus)', ia(2)), 'Location', 'east');
    title('Zoom: 100 ns dead time', 'FontSize', 8); xlabel('Time (\mus)');
    % phase-shift zoom between legs
    subplot(8, 4, [24 28 32]);
    if MODE == 1, ib = [1 4]; else, ib = [5 8]; end
    plot(t*1e6, G(:, ib(1)), 'Color', [0.12 0.37 0.66], 'LineWidth', 1.4); hold on;
    plot(t*1e6, G(:, ib(2)) + 0.4, 'Color', [0.70 0.15 0.12], 'LineWidth', 1.4, 'LineStyle', '--');
    xlim([0 10]); ylim([-3 19]); grid on; set(gca, 'FontSize', 7);
    th = phi_ss(MODE)*S.Ts/2*1e6;
    title(sprintf('Both on (+V): S%d and S%d for %.2f \\mus', ib(1), ib(2), th - 0.1), 'FontSize', 8);
    legend(sprintf('S%d', ib(1)), sprintf('S%d', ib(2)), 'Location', 'east'); xlabel('Time (\mus)');
    print(fig, ['MFID_Gates_' names{MODE} '.png'], '-dpng', '-r130');
end
fprintf('Figures saved: MFID_Gates_G2V.png, MFID_Gates_V2G.png, MFID_Gates_LDC.png\n');
