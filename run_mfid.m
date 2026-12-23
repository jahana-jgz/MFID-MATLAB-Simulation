%% RUN_MFID  Main script: MFID simulation in G2V, V2G and LDC modes
% Scaled 48 V / 24 V / 12 V version of
%   I. Kim, J.-W. Park, "Multifunctional Integrated DC-DC Converter for
%   Electric Vehicles", IEEE TPEL, vol. 39, no. 6, June 2024.
%
% Usage: put all mfid_*.m files in one folder, cd there, run this script.
% Runtime: a few seconds per mode in MATLAB (plain MATLAB, no toolboxes).

clear; close all; clc;
P = mfid_params();
P.loadType = 'R';          % 'R' = voltage regulation (slides), 'battery' = CC charging (mfid.slx)
mfid_design_check(P);

modes = {'G2V', 'V2G', 'LDC'};
res = cell(1, 3);
for m = 1:3
    fprintf('Simulating %s mode ... ', modes{m});
    tic; res{m} = mfid_simulate(modes{m}, P); fprintf('done (%.1f s)\n', toc);
    fig = mfid_plot(res{m}, P);
    print(fig, ['MFID_' modes{m} '_' P.loadType '.png'], '-dpng', '-r130');
end

%% Summary table
fprintf('\n%-5s %-34s %7s %7s %7s %7s %7s %7s %7s\n', 'Mode', 'Winding / path', 'Vin', 'Vout', 'Iout', 'Pout', 'Eff %', 'Phase', 'Ripple');
for m = 1:3
    R = res{m};
    fprintf('%-5s %-34s %7.1f %7.2f %7.2f %7.1f %7.1f %7.3f %7.3f\n', R.mode, R.desc, R.Vin, R.Vo, R.Iload, R.Pout, R.eff, R.phi, R.ripple);
end
fprintf('\nFigures saved as MFID_<mode>_%s.png\n', P.loadType);
