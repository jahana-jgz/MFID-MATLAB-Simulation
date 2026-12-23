function S = mfid_sim_setup(MODE, ~)
% MFID_SIM_SETUP  Workspace variables for the Simulink model mfid_simulink.slx
%   MODE : 1 = G2V, 2 = V2G, 3 = LDC
%
% All three ports are batteries (Battery (Table-Based) blocks):
%   12 V "grid" battery : 6 lead-acid cells  (about 12.2 V at 50 % SOC)
%   24 V HVB            : 12 cells           (about 24.5 V)
%   6 V LPB             : 3 cells            (about 6.1 V)
%   (variable suffixes 24/48/12 = grid/HVB/LPB port, kept from the 48 V design)
% In each mode one battery discharges and another is charged at constant
% current (CC) so that the charging power is P.Pout (100 W).
%
% The relays M, M1, M2, M3 are modelled as resistors whose value is set
% from the relay table (slide 6): closed = 1 mOhm, open = 1 MOhm. As in the
% paper, the relays only change between runs (before a mode starts).

P = mfid_params();
B = P.bat;
names = {'G2V', 'V2G', 'LDC'};
S.MODE = MODE;  S.mode_name = names{MODE};
rel = P.relay.(names{MODE});

%% Relays (resistors)
Ron = 1e-3;  Roff = 1e6;
S.R_M1 = Roff + (Ron - Roff)*rel.M1;
S.R_M2 = Roff + (Ron - Roff)*rel.M2;
S.R_M3 = Roff + (Ron - Roff)*rel.M3;
S.R_Ma = Roff + (Ron - Roff)*strcmp(rel.M, 'a');
S.R_Mb = Roff + (Ron - Roff)*strcmp(rel.M, 'b');

%% Transformer (Three-Winding Mutual Inductor, perfect coupling)
% winding 1 = Np (48 V side), winding 2 = Ns, winding 3 = Nt
S.L1 = P.Lm;
S.L2 = P.Lm*(P.Ns/P.Np)^2;
S.L3 = P.Lm*(P.Nt/P.Np)^2;
S.Lr = P.Lr;  S.Llk = P.Llk;

%% Capacitors, switches
S.C1 = P.C1;  S.Cdc = P.Cdc;  S.Co = P.CoH;
S.Rds = P.Ron_HV;

%% Timing
S.Ts = P.Ts;  S.td = P.td;
S.dtsim = 50e-9;          % fixed simulation step (s)
S.tStop = P.tStop;

%% Batteries (variables used by the Battery (Table-Based) blocks)
S.SOC_vec = B.SOC_vec;  S.V0cell = B.V0cell;  S.R0cell = B.R0cell;  S.AHcell = B.AHcell;
S.Nser24 = B.Nser24;  S.Npar24 = B.Npar24;  S.SOC0_24 = B.SOC0_24;
S.Nser48 = B.Nser48;  S.Npar48 = B.Npar48;  S.SOC0_48 = B.SOC0_48;
S.Nser12 = B.Nser12;  S.Npar12 = B.Npar12;  S.SOC0_12 = B.SOC0_12;
ocv = @(N, soc) N*interp1(B.SOC_vec, B.V0cell, soc);
V24 = ocv(B.Nser24, B.SOC0_24);  V48 = ocv(B.Nser48, B.SOC0_48);  V12 = ocv(B.Nser12, B.SOC0_12);
S.OCV24 = V24;  S.OCV48 = V48;  S.OCV12 = V12;

%% Initial capacitor voltages = open-circuit voltage of the battery on that node
switch MODE
    case 1, S.v0_Cdc = V24;  Vb = V48;   % G2V : 24 V battery -> charges 48 V HVB
    case 2, S.v0_Cdc = V24;  Vb = V24;   % V2G : 48 V HVB     -> charges 24 V battery
    case 3, S.v0_Cdc = V12;  Vb = V12;   % LDC : 48 V HVB     -> charges 12 V LPB
end
S.v0_Co = V48;
S.v0_C1 = S.v0_Cdc/2;

%% Controller: constant-current charging of the receiving battery
Iref = P.Pout/Vb;
%        1     2    3     4  5      6      7         8         9        10    11
S.CTRL = [MODE, Vb, Iref, 1, P.KpI, P.KiI, P.phiMin, P.phiMax, P.tSoft, P.Ts, P.td];
S.Vref = Vb;  S.Iref = Iref;  S.isBat = 1;  S.Pout = P.Pout;
end
