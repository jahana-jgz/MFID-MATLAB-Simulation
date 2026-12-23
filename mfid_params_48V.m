function P = mfid_params_48V()
% MFID_PARAMS  Design parameters for the 48 V / 24 V / 12 V MFID
% (scaled-down version of Kim & Park, IEEE TPEL vol.39 no.6, 2024).
%
% Naming follows the paper:
%   Np = winding on the HVB side (back-side H-bridge, 48 V battery)
%   Ns = small winding  -> used alone in LDC mode  (48 V -> 12 V)
%   Nt = tertiary       -> used alone in V2G mode  (48 V -> 24 V)
%   Ns+Nt in series     -> used in G2V mode        (24 V -> 48 V)

%% System voltages and power
P.Vdc   = 24;      % "grid" DC link (V)   - slide 15
P.VH    = 48;      % high-voltage battery (V)
P.VL    = 12;      % low-power battery (V)
P.Pout  = 100;     % rated power, all modes (W) - slide 24

%% Transformer  Np : Ns : Nt
% Must satisfy paper eqs (6)-(8) with margin:
%   (6)  Np/(Ns+Nt) * Vdc  >= VH     (G2V, full-bridge rectifier)
%   (7)  2*Nt/Np   * VH    >= Vdc    (V2G, voltage doubler)
%   (8)  2*Ns/Np   * VH    >= VL     (LDC, voltage doubler)
P.Np = 20;  P.Ns = 3;  P.Nt = 6;

%% Switching
P.fs  = 100e3;            % switching frequency (Hz)
P.Ts  = 1/P.fs;
P.fr  = 77.9e3;           % target VDR resonant frequency (Hz), as in paper
P.td  = 1/(4*P.fr);       % dead time (s) = 1/(4 fr) = 3.21 us, as on slide 9 of the presentation
%   Paper eqs (23)-(25) give the MINIMUM dead time (mfid_design_check): 14-27 ns.
%   With 3.21 us the converter cannot reach 100 W (phi saturates at 0.95).
%   For full power and clear ZVS use:  P.td = 100e-9;

%% Magnetics
% Same values as the team's params.m / mfid.slx
P.Llk = 1e-6;             % leakage inductance, referred to Np (48 V) side (H)
P.Lr  = 0.22e-6;          % resonant inductor in series with LV windings (H)
P.Lm  = 2.1e-3;           % magnetizing inductance, referred to Np side (H)

%% Auxiliary capacitors C1 = C2 from paper eq (16), sized in LDC mode
n      = P.Np/P.Ns;
Leq    = P.Lr + P.Llk/n^2;
P.C1   = 1/(8*pi^2*Leq*P.fr^2);
P.C2   = P.C1;

%% Bulk capacitors
P.bulkCaps = false;       % false = NO Cdc and NO Co (batteries directly on the nodes)
P.CoH  = 1e-3;            % Co, across the 48 V battery (F)    - as in params.m
P.Cdc  = 1e-3;            % Cdc, on the 24 V / 12 V side (F)  - as in params.m

%% Semiconductors (used for conduction loss + dead-time calculation)
P.Ron_HV = 20e-3;         % on-resistance, back-side bridge S5-S8 (ohm)  (Rds in mfid.slx)
P.Ron_LV = 20e-3;         % on-resistance, middle bridge S1-S4 (ohm)
P.Coss   = 480e-12;       % output capacitance, back-side switches (F)
P.Cj     = 480e-12;       % output capacitance, middle-side switches (F)

%% Load type
%  'R'       : resistor sized for Pout at rated voltage, PI regulates VOLTAGE
%              (matches the waveforms on slides 25-37)
%  'battery' : output is a battery (Voc + R0), PI regulates mean CURRENT
%              (matches mfid.slx, Iref_G2V = Pout/VH etc.)
P.loadType = 'R';
%% Battery packs (same cell as the team's mfid.slx: 27 Ah, OCV/R0 tables at 25 C)
P.bat.SOC_vec = [0, .1, .25, .5, .75, .9, 1];
P.bat.V0cell  = [3.5057, 3.566, 3.6337, 3.7127, 3.9259, 4.0777, 4.1928];   % V
P.bat.R0cell  = [.0085, .0085, .0087, .0082, .0083, .0085, .0085];         % ohm
P.bat.AHcell  = 27;                                                         % A*h
P.bat.Nser24 = 7;   P.bat.Npar24 = 1;  P.bat.SOC0_24 = 0.5;   % 24 V "grid" battery
P.bat.Nser48 = 13;  P.bat.Npar48 = 1;  P.bat.SOC0_48 = 0.5;   % 48 V HVB
P.bat.Nser12 = 3;   P.bat.Npar12 = 1;  P.bat.SOC0_12 = 0.5;   % 12 V LPB
ocv = @(N, soc) N*interp1(P.bat.SOC_vec, P.bat.V0cell, soc);
r0  = @(N, M, soc) N/M*interp1(P.bat.SOC_vec, P.bat.R0cell, soc);
% equivalent (OCV, R0) of the battery being charged in each mode - MATLAB model
P.Vbat.G2V = ocv(P.bat.Nser48, P.bat.SOC0_48);  P.Rbat.G2V = r0(P.bat.Nser48, P.bat.Npar48, P.bat.SOC0_48);
P.Vbat.V2G = ocv(P.bat.Nser24, P.bat.SOC0_24);  P.Rbat.V2G = r0(P.bat.Nser24, P.bat.Npar24, P.bat.SOC0_24);
P.Vbat.LDC = ocv(P.bat.Nser12, P.bat.SOC0_12);  P.Rbat.LDC = r0(P.bat.Nser12, P.bat.Npar12, P.bat.SOC0_12);
% source battery (discharging) in each mode
P.Vsrc.G2V = ocv(P.bat.Nser24, P.bat.SOC0_24);
P.Vsrc.V2G = ocv(P.bat.Nser48, P.bat.SOC0_48);
P.Vsrc.LDC = P.Vsrc.V2G;

%% Controller (digital PI on phase shift, updated once per switching period)
P.Kp     = 0.03;          % per volt   (voltage loop, loadType 'R')
P.Ki     = 200;          % per volt-second
P.KpI    = 0.03;          % per ampere (current loop, loadType 'battery')
P.KiI    = 200;           % per ampere-second
P.phiMin = 0.0;           % phase-shift limits (fraction of half period)
P.phiMax = 0.95;
P.tSoft  = 5e-3;          % reference soft-start ramp time (s)

%% Simulation
P.dt     = P.Ts/400;      % fixed time step (25 ns)
P.tStop  = 20e-3;         % simulation length per mode (s)

%% Functional-switch (relay) table - slide 6 / paper Table I
%            M     M1  M2  M3     (1 = closed)
P.relay.G2V = struct('M','a','M1',1,'M2',0,'M3',1);
P.relay.V2G = struct('M','a','M1',0,'M2',1,'M3',1);
P.relay.LDC = struct('M','b','M1',1,'M2',1,'M3',0);
end
