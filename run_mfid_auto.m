%% RUN_MFID_AUTO  MFID with AUTOMATIC mode changing (practical operation)
%
% A vehicle scenario drives the converter through all three modes in ONE run:
%     0 ms  driving (ignition on)            -> LDC : HVB charges the 12 V battery
%     8 ms  parked and plugged in            -> G2V : grid (24 V) charges the HVB
%    18 ms  grid requests V2G                -> V2G : HVB feeds the grid
%    28 ms  unplugged, driving again         -> LDC
% The Mode manager block decides the mode and performs every changeover:
%   ramp down -> gates off -> wait for zero current -> open relays ->
%   precharge C1/C2 -> close the relays of the new mode -> soft start
%
% Edit the scenario in mfid_auto_setup.m (SCN). Runtime: a few minutes.

clear; close all; clc;
mdl = 'mfid_auto';
td  = 100e-9;      % dead time for this demo. The slide-9 value 3.21e-6 limits the
                   % power (see the ZVS guide); set td = [] to use P.td from mfid_params.m

S = mfid_auto_setup(td);
fn = fieldnames(S);
for q = 1:numel(fn), assignin('base', fn{q}, S.(fn{q})); end

rebuild = ~exist([mdl '.slx'], 'file');
if ~rebuild
    load_system(mdl);
    rebuild = ~contains(get_param(mdl, 'Description'), mfid_auto_version());
end
if rebuild
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    build_mfid_auto(mdl);
end
load_system(mdl);  open_system(mdl);

fprintf('Simulating the drive/charge scenario (%.0f ms, dead time %.2f us) ... ', S.tStop*1e3, S.td*1e6); tic;
try, Simulink.sdi.clear; catch, end   % free Data Inspector storage before each run
    out = sim(mdl);
fprintf('done (%.0f s)\n', toc);

R = mfid_auto_plot(out.get('mfid_log'), out.get('auto_log'), S);
exportgraphics(gcf, 'MFID_auto_mode_changing.png', 'Resolution', 200);
