function P = mfid_params(Np)
% MFID_PARAMS  Design parameters for the REDUCED-SCALE MFID: 24 V / 12 V / 6 V, 25-50 W
% (scaled-down version of Kim & Park, IEEE TPEL vol.39 no.6, 2024).
% The previous 48 V / 24 V / 12 V, 100 W design is kept in mfid_params_48V.m.
%
% NOTE ON VARIABLE NAMES: the code keeps the old suffixes for the three ports:
%   ...24 = "grid" port   (now 12 V)
%   ...48 = HVB port      (now 24 V)
%   ...12 = LPB port      (now 6 V)
%
%   P = mfid_params()     -> Np = 14 (recommended, all three modes work)
%   P = mfid_params(8)    -> Np = 8  (team's 8:4:2 design - G2V cannot work, see below)
%
% Naming follows the paper:
%   Np = winding on the HVB side (back-side H-bridge, 48 V battery)
%   Ns = small winding  -> used alone in LDC mode  (48 V -> 12 V)
%   Nt = tertiary       -> used alone in V2G mode  (48 V -> 24 V)
%   Ns+Nt in series     -> used in G2V mode        (24 V -> 48 V)

%% System voltages and power
P.Vdc   = 12;      % "grid" port (V)
P.VH    = 24;      % high-voltage battery (V)
P.VL    = 6;       % low-power battery (V)
P.Pout  = 50;      % rated power, all modes (W)   (range 25-50 W)

%% Transformer  Np : Ns : Nt
% Must satisfy paper eqs (6)-(8) with margin:
%   (6)  Np/(Ns+Nt) * Vdc  >= VH     (G2V, full-bridge rectifier)
%   (7)  2*Nt/Np   * VH    >= Vdc    (V2G, voltage doubler)
%   (8)  2*Ns/Np   * VH    >= VL     (LDC, voltage doubler)
% Team's turns: Np = 8, N12 (= Nt, 12 V port) = 4, N6 (= Ns, 6 V port) = 2.
%   G2V with 8:4:2 : (8/6)*12.2 V = 16.3 V  <  24.5 V battery  -> no power flow
% Recommended: keep Nt = 4 and Ns = 2, use Np = 14:
%   (6) G2V : 14/6 *12.2 = 28.6 V (+17 %)   (7) V2G : 2*4/14*24.5 = 14.0 V (+14 %)
%   (8) LDC : 2*2/14*24.5 = 7.0 V (+14 %)
if nargin < 1 || isempty(Np), Np = 14; end
P.Np = Np;  P.Ns = 2;  P.Nt = 4;

%% Switching
P.fs  = 100e3;            % switching frequency (Hz)
P.Ts  = 1/P.fs;
P.fr  = 77.9e3;           % target VDR resonant frequency (Hz), as in paper
P.td  = 100e-9;           % dead time (s). Paper eqs (23)-(25) minimum: see mfid_design_check.
%   (1/(4 fr) = 3.21 us from slide 9 is far too long: ZVS and power are lost.)

%% Magnetics
% Scaled from the 48 V / 100 W design with the same per-unit impedance:
% Zbase = V^2/P goes from 48^2/100 = 23 ohm to 24^2/50 = 11.5 ohm  -> L x 0.5
% (so the converter needs the same phase shift for rated power)
P.Llk = 0.5e-6;           % leakage inductance, referred to Np (24 V) side (H)
P.Lr  = 0.11e-6;          % resonant inductor in series with LV windings (H)
P.Lm  = 1.05e-3;          % magnetizing inductance, referred to Np side (H)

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
% 40-60 V MOSFETs for the 24 V rail (typical 60 V TO-220 class device)
P.Vds_rating = 60;        % MOSFET voltage rating (V)
P.Ron_HV = 10e-3;         % on-resistance, back-side bridge S5-S8 (ohm)
P.Ron_LV = 10e-3;         % on-resistance, middle bridge S1-S4 (ohm)
P.Coss   = 500e-12;       % output capacitance, back-side switches (F)
P.Cj     = 500e-12;       % output capacitance, middle-side switches (F)
P.Vrelay_rating = 24;     % relay contact voltage rating (V)

%% Load type
%  'R'       : resistor sized for Pout at rated voltage, PI regulates VOLTAGE
%              (matches the waveforms on slides 25-37)
%  'battery' : output is a battery (Voc + R0), PI regulates mean CURRENT
%              (matches mfid.slx, Iref_G2V = Pout/VH etc.)
P.loadType = 'R';
%% Battery packs: sealed lead-acid (SLA), 2 V cells, 7 Ah  (6 V = 3 cells, 12 V = 6, 24 V = 12)
% Typical OCV vs SOC of a lead-acid cell at 25 C; R0 = 3.5 mOhm per cell (12 V 7 Ah ~ 21 mOhm).
% Change these tables if you use other batteries (e.g. LiFePO4: 2S / 4S / 8S).
P.bat.SOC_vec = [0, .1, .25, .5, .75, .9, 1];
P.bat.V0cell  = [1.94, 1.96, 2.00, 2.04, 2.08, 2.11, 2.13];                % V
P.bat.R0cell  = 3.5e-3*ones(1, 7);                                          % ohm
P.bat.AHcell  = 7;                                                          % A*h
P.bat.Nser24 = 6;   P.bat.Npar24 = 1;  P.bat.SOC0_24 = 0.5;   % 12 V "grid" battery (6 cells)
P.bat.Nser48 = 12;  P.bat.Npar48 = 1;  P.bat.SOC0_48 = 0.5;   % 24 V HVB            (12 cells)
P.bat.Nser12 = 3;   P.bat.Npar12 = 1;  P.bat.SOC0_12 = 0.5;   % 6 V LPB             (3 cells)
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
