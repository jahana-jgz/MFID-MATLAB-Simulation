function S = mfid_auto_setup(td)
% MFID_AUTO_SETUP  Workspace variables for mfid_auto.slx (automatic mode changing)
%   td : dead time (s). Default: P.td from mfid_params.m
%
% Scenario (edit SCN to make your own drive/charge cycle):
%   rows = [t_start  ignition  plug_in  v2g_request]
P = mfid_params();
if nargin < 1 || isempty(td), td = P.td; end

S = mfid_sim_setup(3);                 % batteries, magnetics, switches, ...
S = rmfield(S, {'R_M1', 'R_M2', 'R_M3', 'R_Ma', 'R_Mb', 'CTRL', 'MODE', 'mode_name'});
S.td = td;
S.v0_C1 = S.OCV12/2;                   % C1/C2 start discharged to the 12 V level
S.Rpre  = 10;                          % precharge resistor (ohm)
S.tStop = 36e-3;

%% vehicle scenario
S.SCN = [ 0      1  0  0;              % driving             -> LDC
          8e-3   0  1  0;              % parked + plugged in  -> G2V
          18e-3  0  1  1;              % grid asks for V2G    -> V2G
          28e-3  1  0  0];             % unplugged, driving   -> LDC

%% converter controller: [Kp Ki phiMin phiMax Ts td]
S.CTRLA = [P.KpI, P.KiI, P.phiMin, P.phiMax, P.Ts, td];

%% mode manager
Iref = P.Pout ./ [S.OCV48, S.OCV24, S.OCV12];     % CC charging, 100 W
tSoft   = 2e-3;     % soft start of the new mode
tRamp   = 0.5e-3;   % ramp the current down before stopping
tWait   = 0.1e-3;   % minimum time with gates off
tRelay  = 0.5e-3;   % relay operate/settle time (real relays 10-20 ms; shortened to keep the run short)
I0      = 0.2;      % "zero current" threshold for opening relays (A)
Vtol    = 0.5;      % precharge finished when |VX - Vbattery| < Vtol (V)
tPreMax = 1.5e-3;   % precharge / stop timeout (s)
%        1-3   4         5         6     7     8     9      10     11     12      13  14    15
S.AUTO = [Iref, S.OCV24, S.OCV12, 0.30, 0.95, 0.30, tSoft, tRamp, tWait, tRelay, I0, Vtol, tPreMax];
S.mode_names = {'IDLE', 'G2V', 'V2G', 'LDC'};
end
