%% RUN_MFID_ZVS  ZVS demonstration on the Simulink model (like slide 9)
%
% Runs one or more modes and, for the last switching period, plots around the
% turn-on of two low-side switches:
%   left  column : leg-B switch  (S4 in G2V, S8 in V2G/LDC)  -> expected ZVS
%   right column : leg-A switch  (S2 in G2V, S6 in V2G/LDC)  -> for comparison
% Rows: gate voltage Vgs, drain-source voltage Vds, switch current (drain->source).
% ZVS = Vds is already ~0 V (body diode conducting, current negative) when
% the gate goes high.
%
% The dead time comes from mfid_params.m (P.td). To compare, change it there,
% e.g. P.td = 100e-9, and run again. Live view: open the scopes
% "Scope ZVS G2V (S4 ...)" or "Scope ZVS V2G-LDC (S8 ...)" and zoom to one gate edge.

clear; close all; clc;
mdl   = 'mfid_simulink';
modes = [1 2 3];                 % 1 = G2V, 2 = V2G, 3 = LDC

% rebuild if the saved model is older than the ZVS version
rebuild = ~exist([mdl '.slx'], 'file');
if ~rebuild
    load_system(mdl);
    rebuild = ~contains(get_param(mdl, 'Description'), mfid_build_version());
end
if rebuild
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    build_mfid_simulink(mdl);
end
load_system(mdl);

fig = figure('Color', 'w', 'Position', [30 30 1500 900]);
Rz = struct();
for MODE = modes
    S = mfid_sim_setup(MODE);
    fn = fieldnames(S);
    for q = 1:numel(fn), assignin('base', fn{q}, S.(fn{q})); end
    fprintf('Simulating %s (dead time %.2f us) ... ', S.mode_name, S.td*1e6); tic;
    try, Simulink.sdi.clear; catch, end   % free Data Inspector storage before each run
    out = sim(mdl);
    fprintf('done (%.0f s)\n', toc);

    Lg = out.get('mfid_log');
    if ndims(Lg) == 3, Lg = reshape(Lg, size(Lg,1)*size(Lg,2), size(Lg,3)).'; end
    if size(Lg,1) < size(Lg,2), Lg = Lg.'; end
    t = Lg(:,1);  ip = Lg(:,7);  iLr = Lg(:,8);  g = Lg(:,11:18);
    Vds = Lg(:,22:25);                               % S2 S4 S6 S8

    if MODE == 1      % G2V: middle bridge active
        sw = {'S4', 'S2'};  gcol = [4 2];  vcol = [2 1];
        isw = {iLr, -iLr};                           % current down through S4 / S2
        iname = 'i_{Lr}';
    else              % V2G / LDC: back bridge active
        sw = {'S8', 'S6'};  gcol = [8 6];  vcol = [4 3];
        isw = {-ip, ip};                             % current down through S8 / S6
        iname = 'i_p';
    end

    for c = 1:2
        gk = g(:, gcol(c));
        r  = find(diff(gk) > 0.5);                   % sample before each gate rise
        r  = r(r < numel(t) - round(2e-6/S.dtsim));  % keep edges with room after them
        k0 = r(end);
        w0 = round((S.td + 1.0e-6)/S.dtsim);         % show dead time + 1 us before
        w1 = round(1.5e-6/S.dtsim);                  % and 1.5 us after the edge
        sel = max(1, k0-w0):min(numel(t), k0+w1);
        tu  = (t(sel) - t(k0+1))*1e6;                % time from gate rise (us)
        vds0 = Vds(k0, vcol(c));  i0 = isw{c}(k0);
        zvs  = abs(vds0) < 1 && i0 < 0;
        Rz.(S.mode_name).(sw{c}) = struct('Vds', vds0, 'i', i0, 'ZVS', zvs);

        col = (MODE-1)*2 + c;   % 6 columns: G2V S4 S2 | V2G S8 S6 | LDC S8 S6
        subplot(3, 6, col);
        stairs(tu, 15*gk(sel), 'k', 'LineWidth', 1.4); hold on;
        xline(-S.td*1e6, ':', 'Color', [0.5 0.5 0.5]);  xline(0, ':', 'Color', [0.5 0.5 0.5]);
        ylim([-2 17]); grid on; ylabel('V_{gs} (V)');
        title(sprintf('%s - %s', S.mode_name, sw{c}));
        if c == 1, text(-S.td*1e6, 16, sprintf(' t_d = %.2f \\mus', S.td*1e6), 'FontSize', 8); end

        subplot(3, 6, col + 6);
        plot(tu, Vds(sel, vcol(c)), 'b', 'LineWidth', 1.4); hold on;
        xline(0, ':', 'Color', [0.5 0.5 0.5]);  grid on; ylabel('V_{ds} (V)');
        if zvs, s = 'V_{ds} \approx 0 at gate rise: ZVS'; clr = [0 0.5 0];
        else,   s = sprintf('V_{ds} = %.1f V at gate rise: no ZVS', vds0); clr = [0.8 0 0]; end
        title(s, 'Color', clr, 'FontSize', 8);

        subplot(3, 6, col + 12);
        plot(tu, isw{c}(sel), 'r', 'LineWidth', 1.4); hold on;
        yline(0, 'k:');  xline(0, ':', 'Color', [0.5 0.5 0.5]);  grid on;
        xlabel('time from gate rise (\mus)'); ylabel(sprintf('i_{%s} (A)', sw{c}));
        title(sprintf('%.2f A at turn-on (from %s)', i0, iname), 'FontSize', 8);
    end
    ss = t > 0.8*t(end);              % charging current: IHV (G2V), Igrid (V2G), ILPB (LDC)
    fprintf('   %s: charging current %.2f A (ref %.2f A), phi = %.2f\n', S.mode_name, ...
            mean(Lg(ss, 3 + MODE)), S.Iref, mean(Lg(ss, 10)));
end
sgtitle(sprintf('ZVS check in the Simulink model: dead time t_d = %.2f \\mus, f_s = 100 kHz', S.td*1e6));
exportgraphics(fig, sprintf('MFID_ZVS_td_%.0fns.png', S.td*1e9), 'Resolution', 200);

fprintf('\nSwitch   Vds before gate rise   current at turn-on   ZVS\n');
mn = fieldnames(Rz);
for a = 1:numel(mn)
    sn = fieldnames(Rz.(mn{a}));
    for b = 1:numel(sn)
        r = Rz.(mn{a}).(sn{b});
        if r.ZVS, z = 'yes'; else, z = 'no'; end
        fprintf('%s %s   %8.2f V              %7.2f A          %s\n', mn{a}, sn{b}, r.Vds, r.i, z);
    end
end
