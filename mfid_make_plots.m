%% MFID_MAKE_PLOTS  Run the Simulink model and save ALL result plots as PNG files
%
% Just type   mfid_make_plots   in the Command Window.
% For each mode chosen below it:
%   1. loads the workspace variables, runs mfid_simulink.slx
%   2. checks the logged data (prints samples, time range, NaN count)
%   3. makes and saves these figures in the folder  plots\ :
%        <MODE>_1_overview.png      summary figure (voltages, currents, gates, transformer currents)
%        <MODE>_2_current_phi.png   charging current vs reference + phase shift (closed loop)
%        <MODE>_3_voltages_soc.png  battery voltages and SOC of the three batteries
%        <MODE>_4_gates.png         all 8 gate pulses, last 3 switching periods
%        <MODE>_5_transformer.png   transformer currents and voltage ripple, last 3 periods
%        <MODE>_6_zvs.png           ZVS check: Vgs, Vds, current at turn-on (leg-B switch)
%   4. prints a results table and saves it as plots\results.csv
%
% Uses the design in mfid_params.m (24 V / 12 V / 6 V, P.Pout = 50 W).

clear; close all; clc;
mdl   = 'mfid_simulink';
modes = [1 2 3];                 % 1 = G2V, 2 = V2G, 3 = LDC   (e.g. modes = 3 for LDC only)
outdir = 'plots';
if ~exist(outdir, 'dir'), mkdir(outdir); end

%% build / load the model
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

T = table();
for MODE = modes
    %% 1) run
    S = mfid_sim_setup(MODE);
    fn = fieldnames(S);
    for q = 1:numel(fn), assignin('base', fn{q}, S.(fn{q})); end
    fprintf('\n=== %s: simulating %.0f ms ... ', S.mode_name, S.tStop*1e3); tic;
    try, Simulink.sdi.clear; catch, end   % free Data Inspector storage before each run
    out = sim(mdl);
    fprintf('done (%.0f s)\n', toc);

    %% 2) data + check
    Lg = mfid_getlog(out, 'mfid_log');
    fprintf('  log: %d samples x %d signals, t = %.4g ... %.4g s, NaN values: %d\n', ...
            size(Lg,1), size(Lg,2), Lg(1,1), Lg(end,1), nnz(isnan(Lg)));
    if size(Lg,2) < 21 || Lg(end,1) < 0.5*S.tStop || any(isnan(Lg(:)))
        warning('%s: the logged data is incomplete or contains NaN - plots skipped. Check Debug > Diagnostics in Simulink.', S.mode_name);
        continue;
    end
    t = Lg(:,1);  tm = t*1e3;
    VH = Lg(:,2); VX = Lg(:,3); IHV = Lg(:,4); Ig = Lg(:,5); IL = Lg(:,6);
    ip = Lg(:,7); iLr = Lg(:,8); iM2 = Lg(:,9); phi = Lg(:,10);
    g  = Lg(:,11:18); soc = Lg(:,19:21);
    hasVds = size(Lg,2) >= 25;
    if hasVds, Vds = Lg(:,22:25); end            % S2 S4 S6 S8

    switch MODE
        case 1, Vin = VX; Iin = -Ig;  Vo = VH; Io = IHV; nIn = '12 V grid'; nOut = '24 V HVB';
                gs = 1:4; sw = 'S4'; vcol = 2; isw = iLr;  iw = iLr; iname = 'i_{Lr}';
        case 2, Vin = VH; Iin = -IHV; Vo = VX; Io = Ig;  nIn = '24 V HVB';  nOut = '12 V grid';
                gs = 5:8; sw = 'S8'; vcol = 4; isw = -ip; iw = iM2; iname = 'i_{M2}';
        otherwise, Vin = VH; Iin = -IHV; Vo = VX; Io = IL; nIn = '24 V HVB'; nOut = '6 V LPB';
                gs = 5:8; sw = 'S8'; vcol = 4; isw = -ip; iw = iLr; iname = 'i_{Lr}';
    end
    w = max(1, round(S.Ts/S.dtsim));            % samples per switching period
    Ioav = movmean(Io, w);  Iinav = movmean(Iin, w);
    ss = t > 0.8*t(end);                        % steady-state window
    z  = t >= t(end) - 3*S.Ts;  tz = (t(z) - t(find(z,1)))*1e6;
    tag = fullfile(outdir, S.mode_name);

    %% 3a) overview (same as run_mfid_simulink)
    R = mfid_sl_plot(Lg, S);
    exportgraphics(gcf, [tag '_1_overview.png'], 'Resolution', 200);

    %% 3b) charging current + phase shift
    f = figure('Color', 'w', 'Position', [50 50 1000 650]);
    subplot(2,1,1);
    plot(tm, Io, 'Color', [0.75 0.85 1]); hold on;
    plot(tm, Ioav, 'b', 'LineWidth', 1.6);
    yline(S.Iref, 'r--', sprintf('I_{ref} = %.2f A', S.Iref), 'LineWidth', 1.2);
    grid on; ylabel('A'); legend('instantaneous', '1-period average', 'Location', 'southeast');
    title(sprintf('%s: charging current into the %s - %.3f A (ref %.3f A)', S.mode_name, nOut, R.Io, S.Iref));
    subplot(2,1,2);
    plot(tm, phi, 'k', 'LineWidth', 1.5); grid on; ylim([0 1]);
    yline(S.CTRL(8), 'r:', '\phi max');
    xlabel('Time (ms)'); ylabel('\phi'); title(sprintf('Phase shift from the PI controller (steady state %.3f)', R.phi));
    exportgraphics(f, [tag '_2_current_phi.png'], 'Resolution', 200);

    %% 3c) voltages and SOC
    f = figure('Color', 'w', 'Position', [70 70 1000 650]);
    subplot(2,1,1);
    plot(tm, VH, 'LineWidth', 1.2); hold on; plot(tm, VX, 'LineWidth', 1.2); grid on;
    ylabel('V'); legend('V_H (24 V HVB)', 'V_X (12 V grid / 6 V LPB side)', 'Location', 'best');
    title(sprintf('%s: battery voltages (source %s %.2f V, charged %s %.2f V)', S.mode_name, nIn, R.Vin, nOut, R.Vo));
    subplot(2,1,2);
    plot(tm, 100*(soc - soc(1,:)), 'LineWidth', 1.3); grid on;
    xlabel('Time (ms)'); ylabel('\Delta SOC (%)');
    legend('12 V grid', '6 V LPB', '24 V HVB', 'Location', 'best');
    title('Change of state of charge (+ = charging, - = discharging)');
    exportgraphics(f, [tag '_3_voltages_soc.png'], 'Resolution', 200);

    %% 3d) 8 gate pulses
    f = figure('Color', 'w', 'Position', [90 90 1000 650]);
    for k = 1:8
        subplot(8,1,k);
        stairs(tz, 15*g(z,k), 'LineWidth', 1.3, 'Color', [0.1 0.3 0.7]*(ismember(k, gs)) + [0.6 0.6 0.6]*(~ismember(k, gs)));
        ylim([-2 17]); ylabel(sprintf('S%d', k)); grid on;
        if k < 8, set(gca, 'XTickLabel', []); end
    end
    xlabel('Time (\mus)');
    sgtitle(sprintf('%s: gate pulses S1-S8 (0/15 V), active bridge S%d-S%d, \\phi = %.2f', ...
            S.mode_name, gs(1), gs(end), R.phi));
    exportgraphics(f, [tag '_4_gates.png'], 'Resolution', 200);

    %% 3e) transformer currents and voltage ripple
    f = figure('Color', 'w', 'Position', [110 110 1000 650]);
    subplot(2,1,1);
    plot(tz, ip(z), 'LineWidth', 1.4); hold on; plot(tz, iw(z), 'LineWidth', 1.4); grid on;
    ylabel('A'); legend('i_p (24 V winding)', [iname ' (12 V / 6 V side)'], 'Location', 'best');
    title(sprintf('%s: transformer currents, last 3 periods', S.mode_name));
    subplot(2,1,2);
    plot(tz, Vo(z), 'LineWidth', 1.4); grid on; xlabel('Time (\mus)'); ylabel('V');
    title(sprintf('Voltage of the charged battery (%s): ripple %.2f V p-p', nOut, max(Vo(ss)) - min(Vo(ss))));
    exportgraphics(f, [tag '_5_transformer.png'], 'Resolution', 200);

    %% 3f) ZVS check of the leg-B low-side switch
    if hasVds
        gk = g(:, gs(4));
        r  = find(diff(gk) > 0.5);  r = r(r < numel(t) - round(2e-6/S.dtsim));
        k0 = r(end);
        sel = max(1, k0 - round((S.td + 1e-6)/S.dtsim)) : min(numel(t), k0 + round(1.5e-6/S.dtsim));
        tu = (t(sel) - t(k0+1))*1e6;
        zvs = abs(Vds(k0, vcol)) < 1 && isw(k0) < 0;
        f = figure('Color', 'w', 'Position', [130 130 900 650]);
        subplot(3,1,1); stairs(tu, 15*gk(sel), 'k', 'LineWidth', 1.4); ylim([-2 17]); grid on; ylabel('V_{gs} (V)');
        title(sprintf('%s: turn-on of %s (dead time %.0f ns)', S.mode_name, sw, S.td*1e9));
        subplot(3,1,2); plot(tu, Vds(sel, vcol), 'b', 'LineWidth', 1.4); grid on; ylabel('V_{ds} (V)');
        if zvs, title('V_{ds} \approx 0 before the gate rises: ZVS', 'Color', [0 0.5 0]);
        else,   title(sprintf('V_{ds} = %.1f V at gate rise: no ZVS', Vds(k0, vcol)), 'Color', [0.8 0 0]); end
        subplot(3,1,3); plot(tu, isw(sel), 'r', 'LineWidth', 1.4); grid on; yline(0, 'k:');
        xlabel('time from gate rise (\mus)'); ylabel(sprintf('i_{%s} (A)', sw));
        exportgraphics(f, [tag '_6_zvs.png'], 'Resolution', 200);
    end

    %% 4) results row
    T = [T; table(string(S.mode_name), R.Vin, R.Vo, R.Iin, R.Io, S.Iref, R.Pin, R.Pout, R.eff, R.phi, ...
                  'VariableNames', {'Mode','Vin_V','Vout_V','Iin_A','Iout_A','Iref_A','Pin_W','Pout_W','Eff_pct','Phi'})]; %#ok<AGROW>
    fprintf('  %s: Iout %.3f A (ref %.3f A), Pout %.1f W, efficiency %.1f %%, phi %.3f\n', ...
            S.mode_name, R.Io, S.Iref, R.Pout, R.eff, R.phi);
end

disp(T);
if ~isempty(T), writetable(T, fullfile(outdir, 'results.csv')); end
fprintf('\nAll figures saved in the folder "%s".\n', fullfile(pwd, outdir));
