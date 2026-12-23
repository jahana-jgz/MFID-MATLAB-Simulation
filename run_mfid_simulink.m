%% RUN_MFID_SIMULINK  Runs the Simulink/Simscape MFID model in all 3 modes
% 1. Builds mfid_simulink.slx the first time (build_mfid_simulink.m).
% 2. For each mode, sets the relay positions and battery data (mfid_sim_setup.m),
%    simulates, and plots the results like slides 25-37.
% All three ports are batteries; in each mode the receiving battery is
% charged at constant current (P.Pout in mfid_params.m, 50 W).
% For all plots saved as PNG files use mfid_make_plots.m instead.
%
% Requires Simulink + Simscape + Simscape Electrical.
% Each mode simulates 20 ms with a 50 ns step (about 1-3 minutes per mode).

clear; close all; clc;
mdl      = 'mfid_simulink';
modes    = 1      % 1 = G2V, 2 = V2G, 3 = LDC  (e.g. modes = 3 runs LDC only)

% build the model if it is missing or was made by another version of the builder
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
open_system(mdl);

results = {};
for MODE = modes
    S = mfid_sim_setup(MODE);
    fn = fieldnames(S);
    for q = 1:numel(fn), assignin('base', fn{q}, S.(fn{q})); end

    fprintf('Simulating %s mode in Simulink ... ', S.mode_name);
    tic;
    try, Simulink.sdi.clear; catch, end   % free Data Inspector storage before each run
    out = sim(mdl);
    fprintf('done (%.0f s)\n', toc);

    Lg = mfid_getlog(out, 'mfid_log');
    R = mfid_sl_plot(Lg, S);
    print(gcf, ['MFID_Simulink_' S.mode_name '_battery.png'], '-dpng', '-r130');
    results{end+1} = R; %#ok<SAGROW>
end

fprintf('\n%-5s %8s %8s %8s %8s %8s %8s %8s\n', 'Mode', 'Vin', 'Vout', 'Iout', 'Iref', 'Pout', 'Eff %', 'Phase');
for q = 1:numel(results)
    R = results{q};
    fprintf('%-5s %8.2f %8.2f %8.2f %8.2f %8.1f %8.1f %8.3f\n', R.mode, R.Vin, R.Vo, R.Io, R.Iref, R.Pout, R.eff, R.phi);
end
