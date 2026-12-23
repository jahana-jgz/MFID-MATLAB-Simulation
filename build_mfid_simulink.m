function build_mfid_simulink(mdl)
% BUILD_MFID_SIMULINK  Builds mfid_simulink.slx: the complete MFID circuit
% (paper Fig. 1, scaled to 24 V / 12 V / 6 V (mfid_params.m)) in Simscape Electrical.
%
%   * Middle-side H-bridge S1-S4, C1/C2, 24 V "grid" branch (relay M = a)
%     (Cdc and Co are only added when P.bulkCaps = true in mfid_params.m)
%     and 12 V LPB branch (relay M = b)
%   * Three-winding transformer (Np, Ns, Nt), Lr, Llk, relays M1, M2, M3
%   * Back-side H-bridge S5-S8, 48 V HVB branch
%   * MATLAB Function block: digital PI + phase-shift gates with dead time
%   * Scopes and a To Workspace log (mfid_log) for run_mfid_simulink.m
%
% Requires Simulink, Simscape and Simscape Electrical (same libraries as
% the team's mfid.slx). Run once; it saves mfid_simulink.slx in the
% current folder.

if nargin < 1, mdl = 'mfid_simulink'; end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end

% workspace variables must exist so block parameters can be evaluated
S = mfid_sim_setup(1);
Pp = mfid_params();
useCaps = isfield(Pp, 'bulkCaps') && Pp.bulkCaps;   % false -> no Cdc and no Co
f = fieldnames(S);
for q = 1:numel(f), assignin('base', f{q}, S.(f{q})); end

fprintf('build_mfid_simulink %s (batteries on all three ports, bulk caps: %d)\n', mfid_build_version(), useCaps);
new_system(mdl);
open_system(mdl);
global MFID_MDL
MFID_MDL = mdl;

%% Library blocks (located by name, so line breaks in names do not matter)
L.RES  = findlib('fl_lib',       'Resistor');
L.CAP  = findlib('fl_lib',       'Capacitor');
L.IND  = findlib('fl_lib',       'Inductor');
L.GND  = findlib('fl_lib',       'Electrical Reference');
L.ISEN = findlib('fl_lib',       'Current Sensor');
L.VSEN = findlib('fl_lib',       'Voltage Sensor');
L.MOS  = findlib('ee_lib',       'MOSFET (Ideal, Switching)');
L.XFMR = findlib('ee_lib',       'Three-Winding Mutual Inductor');
L.SOLV = findlib('nesl_utility', 'Solver Configuration');
L.S2PS = findlib('nesl_utility', 'Simulink-PS Converter');
L.PS2S = findlib('nesl_utility', 'PS-Simulink Converter');
try
    L.BAT = findlib('ee_lib', 'Battery (Table-Based)');
catch
    L.BAT = findlib('batteryecm_lib', 'Battery (Table-Based)');
end

%% ================= LOW-VOLTAGE SIDE =================
% 24 V "grid" battery (7S) through relay M(a)
Bg  = addbat(L.BAT, 'Battery 12V grid (6 cells)', [ 30 100  50  60], '24');
Ig  = addb(L.ISEN, 'I_grid',     [120  35  40  40]);
Ma  = addb(L.RES,  'Relay M (a)',[200  40  50  30], 'R', 'R_Ma');
% 12 V low-power battery (3S) through relay M(b)
BL  = addbat(L.BAT, 'Battery 6V LPB (3 cells)',  [ 30 310  50  60], '12');
IL  = addb(L.ISEN, 'I_LPB',      [120 245  40  40]);
Mb  = addb(L.RES,  'Relay M (b)',[200 250  50  30], 'R', 'R_Mb');

if useCaps
    Cdc = addb(L.CAP,  'Cdc',        [300 160  40  50], 'c', 'Cdc', 'r', '1e-6');
    setcap(Cdc, 'v0_Cdc');
end
VXs = addb(L.VSEN, 'V_X',        [360 160  40  50]);
C1  = addb(L.CAP,  'C1',         [430 100  40  50], 'c', 'C1', 'r', '1e-6');
setcap(C1, 'v0_C1');
C2  = addb(L.CAP,  'C2',         [430 260  40  50], 'c', 'C1', 'r', '1e-6');
setcap(C2, 'v0_C1');
trysetp(C2, 'v_priority', 'Low');   % Cdc || (C1+C2) is a capacitor loop: let C2 follow

S1  = addmos(L.MOS, 'S1', [520  60  50  60]);
S2  = addmos(L.MOS, 'S2', [520 260  50  60]);
S3  = addmos(L.MOS, 'S3', [620  60  50  60]);
S4  = addmos(L.MOS, 'S4', [620 260  50  60]);

M1  = addb(L.RES,  'Relay M1',   [700 120  50  30], 'R', 'R_M1');
ILr = addb(L.ISEN, 'I_Lr',       [770 115  40  40]);
Lr  = addb(L.IND,  'Lr',         [830 120  50  30], 'l', 'Lr', 'r', '0');
M2  = addb(L.RES,  'Relay M2',   [700 200  50  30], 'R', 'R_M2');
IM2 = addb(L.ISEN, 'I_M2',       [770 195  40  40]);
M3  = addb(L.RES,  'Relay M3',   [700 280  50  30], 'R', 'R_M3');

%% ================= TRANSFORMER =================
T   = addb(L.XFMR, 'Transformer Np:Ns:Nt', [930 120 70 180], ...
           'L1', 'L1', 'L2', 'L2', 'L3', 'L3');
trysetp(T, 'perfectCoupling', 'true');

%% ================= HIGH-VOLTAGE SIDE =================
Llk = addb(L.IND,  'Llk',        [1040 110 50 30], 'l', 'Llk', 'r', '0');
Ip  = addb(L.ISEN, 'I_p',        [1110 105 40 40]);
S5  = addmos(L.MOS, 'S5', [1190  60  50  60]);
S6  = addmos(L.MOS, 'S6', [1190 260  50  60]);
S7  = addmos(L.MOS, 'S7', [1290  60  50  60]);
S8  = addmos(L.MOS, 'S8', [1290 260  50  60]);
if useCaps
    Co  = addb(L.CAP,  'Co',         [1390 160  40  50], 'c', 'Co', 'r', '1e-6');
    setcap(Co, 'v0_Co');
end
VHs = addb(L.VSEN, 'V_H',        [1450 160  40  50]);
IH  = addb(L.ISEN, 'I_HV',       [1520  35  40  40]);
BH  = addbat(L.BAT, 'Battery 24V HVB (12 cells)', [1640 100  50  60], '48');

SOL = addb(L.SOLV, 'Solver Configuration', [300 380 80 40]);

%% ================= ELECTRICAL WIRING =================
% node X (positive rail of the 24 V / 12 V side)
X = lc(C1, 1);
node(mdl, X, [lc(Ma,1), lc(Mb,1), lc(VXs,1), rc(S1,1), rc(S3,1)]);
if useCaps, wire(mdl, X, lc(Cdc,1)); end
% grid branch:  X - M(a) - I_grid - battery(+) ; battery(-) - gnd
% (battery ports: LConn(1) = +, LConn(2) = SOC output, RConn(1) = -)
wire(mdl, rc(Ma,1), lc(Ig,1));
wire(mdl, rc(Ig,2), lc(Bg,1));
wire(mdl, rc(Bg,1), gnd(mdl, L.GND, [40 200]));
% LPB branch
wire(mdl, rc(Mb,1), lc(IL,1));
wire(mdl, rc(IL,2), lc(BL,1));
wire(mdl, rc(BL,1), gnd(mdl, L.GND, [40 410]));
% Cdc, sensor, C1/C2 midpoint Y
if useCaps, wire(mdl, rc(Cdc,1), gnd(mdl, L.GND, [300 240])); end
wire(mdl, rc(VXs,2), gnd(mdl, L.GND, [360 240]));
Y = rc(C1, 1);
wire(mdl, Y, lc(C2, 1));
wire(mdl, rc(C2,1), gnd(mdl, L.GND, [430 340]));
% middle-side bridge: leg A = S1/S2, leg B = S3/S4
A = rc(S1, 2);  wire(mdl, A, rc(S2,1));
B = rc(S3, 2);  wire(mdl, B, rc(S4,1));
wire(mdl, rc(S2,2), gnd(mdl, L.GND, [520 350]));
wire(mdl, rc(S4,2), gnd(mdl, L.GND, [620 350]));
% A - M1 - I_Lr - Lr - Ns dot (p2)
wire(mdl, A, lc(M1,1));
wire(mdl, rc(M1,1), lc(ILr,1));
wire(mdl, rc(ILr,2), lc(Lr,1));
wire(mdl, rc(Lr,1), rc(T,1));                 % p2
% tap: n2 = p3, -> M2 -> I_M2 -> Y
wire(mdl, rc(T,2), rc(T,3));                  % n2 - p3 (series Ns+Nt)
wire(mdl, rc(T,2), lc(M2,1));
wire(mdl, rc(M2,1), lc(IM2,1));
wire(mdl, rc(IM2,2), Y);
% Nt end (n3) - M3 - leg B
wire(mdl, rc(T,4), lc(M3,1));
wire(mdl, rc(M3,1), B);
% Np winding: p1 - Llk - I_p - leg P (S5/S6) ; n1 - leg N (S7/S8)
wire(mdl, lc(T,1), lc(Llk,1));
wire(mdl, rc(Llk,1), lc(Ip,1));
P = rc(S5, 2);  wire(mdl, P, rc(S6,1));  wire(mdl, rc(Ip,2), P);
N = rc(S7, 2);  wire(mdl, N, rc(S8,1));  wire(mdl, lc(T,2), N);
% node H (48 V rail)
H = rc(S5, 1);
node(mdl, H, [rc(S7,1), lc(VHs,1), lc(IH,1)]);
if useCaps, wire(mdl, H, lc(Co,1)); end
wire(mdl, rc(S6,2), gnd(mdl, L.GND, [1190 350]));
wire(mdl, rc(S8,2), gnd(mdl, L.GND, [1290 350]));
if useCaps, wire(mdl, rc(Co,1), gnd(mdl, L.GND, [1390 240])); end
wire(mdl, rc(VHs,2), gnd(mdl, L.GND, [1450 240]));
wire(mdl, rc(IH,2), lc(BH,1));
wire(mdl, rc(BH,1), gnd(mdl, L.GND, [1690 200]));
% solver configuration: must be wired directly into the circuit
% (an Electrical Reference does NOT join separate networks)
wire(mdl, rc(SOL,1), rc(C2,1));        % bottom of C2 = circuit ground

%% ================= MEASUREMENTS =================
meas = {VHs, 'VH', [1450 460]; VXs, 'VX', [360 460]; IH, 'IHV', [1520 520]; ...
        Ig, 'Igrid', [120 520]; IL, 'ILPB', [120 580]};
mpsh = zeros(1, 5);
for q = 1:5
    c = addb(L.PS2S, ['PS-S ' meas{q,2}], [meas{q,3} 40 30]);
    wire(mdl, rc(meas{q,1}, 1), lc(c, 1));
    mpsh(q) = c;
end
% battery state of charge (SOC port = LConn(2))
bats = {Bg, 'SOC24', [30 640]; BL, 'SOC12', [30 700]; BH, 'SOC48', [1640 300]};
socph = zeros(1, 3);
for q = 1:3
    c = addb(L.PS2S, ['PS-S ' bats{q,2}], [bats{q,3} 40 30]);
    wire(mdl, lc(bats{q,1}, 2), lc(c, 1));
    socph(q) = c;
end
xps = {Ip, 'Ip', [1110 640]; ILr, 'ILr', [770 640]; IM2, 'IM2', [830 700]};
xpsh = zeros(1, 3);
for q = 1:3
    c = addb(L.PS2S, ['PS-S ' xps{q,2}], [xps{q,3} 40 30]);
    wire(mdl, rc(xps{q,1}, 1), lc(c, 1));
    xpsh(q) = c;
end

% ZVS probes: drain-source voltage of the LOW-side switch of every leg
% (source is at ground, so Vds = leg-node voltage): S2 (A), S4 (B), S6 (P), S8 (N)
vdsn = {A, 'Vds S2', [470 380]; B, 'Vds S4', [700 380]; P, 'Vds S6', [1130 380]; N, 'Vds S8', [1340 380]};
vdsh = zeros(1, 4);
for q = 1:4
    vs = addb(L.VSEN, vdsn{q,2}, [vdsn{q,3} 40 40]);
    wire(mdl, vdsn{q,1}, lc(vs, 1));
    wire(mdl, rc(vs, 2), gnd(mdl, L.GND, [vdsn{q,3}(1) vdsn{q,3}(2)+70]));
    c = addb(L.PS2S, ['PS-S ' vdsn{q,2}], [vdsn{q,3}(1) vdsn{q,3}(2)+380 40 30]);
    wire(mdl, rc(vs, 1), lc(c, 1));
    vdsh(q) = c;
end

%% ================= CONTROL =================
clk  = addb('simulink/Sources/Clock', 'Clock', [520 760 30 30]);
mux5 = addb('simulink/Signal Routing/Mux', 'Mux meas', [620 820 8 120], 'Inputs', '5');
cst  = addb('simulink/Sources/Constant', 'CTRL', [520 950 60 30], 'Value', 'CTRL');
fcn  = addb('simulink/User-Defined Functions/MATLAB Function', ...
            'Controller + gates', [700 800 160 160]);
code = fileread(which('mfid_ctrl_fcn.m'));
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Controller + gates']);
ch.Script = code;

for q = 1:5, sigwire(mdl, mpsh(q), 1, mux5, q); end
sigwire(mdl, clk, 1, fcn, 1);
% one-step delay on the measurements: breaks the algebraic loop
% sensors -> controller -> gates -> circuit -> sensors (like a real DSP)
mdly = addb('simulink/Discrete/Unit Delay', 'Meas delay', [650 860 30 30], 'SampleTime', 'dtsim');
sigwire(mdl, mux5, 1, mdly, 1);
sigwire(mdl, mdly, 1, fcn, 2);
sigwire(mdl, cst, 1, fcn, 3);

% gates: g (8x1) -> x15 -> demux -> Simulink-PS -> MOSFET gate
gg  = addb('simulink/Math Operations/Gain', 'Gate drive 15 V', [920 815 50 30], 'Gain', '15');
dmx = addb('simulink/Signal Routing/Demux', 'Demux gates', [1010 760 8 240], 'Outputs', '8');
sigwire(mdl, fcn, 1, gg, 1);
sigwire(mdl, gg, 1, dmx, 1);
sw = [S1 S2 S3 S4 S5 S6 S7 S8];
for q = 1:8
    pos = get_param(sw(q), 'Position');
    c = addb(L.S2PS, sprintf('S-PS g%d', q), [pos(1)-60 pos(2)-45 30 26]);
    trysetp(c, 'FilteringAndDerivatives', 'zero');
    sigwire(mdl, dmx, q, c, 1);
    wire(mdl, rc(c, 1), lc(sw(q), 1));
end

%% ================= SCOPES AND LOGGING =================
scV = addscope(mdl, 'Scope Vout (VH, VX)', [1600 460 40 50], 2);
sigwire(mdl, mpsh(1), 1, scV, 1);  sigwire(mdl, mpsh(2), 1, scV, 2);
scI = addscope(mdl, 'Scope I (HV, grid, LPB)', [1600 540 40 60], 3);
sigwire(mdl, mpsh(3), 1, scI, 1);  sigwire(mdl, mpsh(4), 1, scI, 2);  sigwire(mdl, mpsh(5), 1, scI, 3);
scX = addscope(mdl, 'Scope transformer (ip, iLr, iM2)', [1600 640 40 60], 3);
for q = 1:3, sigwire(mdl, xpsh(q), 1, scX, q); end
scG = addscope(mdl, 'Scope gates', [1100 1020 40 40], 1);
sigwire(mdl, fcn, 1, scG, 1);
scP = addscope(mdl, 'Scope phase shift', [920 900 40 40], 1);
sigwire(mdl, fcn, 2, scP, 1);

scS = addscope(mdl, 'Scope SOC (24V, 12V, 48V)', [1600 720 40 60], 3);
for q = 1:3, sigwire(mdl, socph(q), 1, scS, q); end

% ZVS scopes: gate (0/15 V), Vds and switch-leg current of the ZVS switch
scZ1 = addscope(mdl, 'Scope ZVS G2V (S4: Vgs, Vds, iLr)', [1100 1100 40 60], 3);
sigwire(mdl, dmx, 4, scZ1, 1);  sigwire(mdl, vdsh(2), 1, scZ1, 2);  sigwire(mdl, xpsh(2), 1, scZ1, 3);
scZ2 = addscope(mdl, 'Scope ZVS V2G-LDC (S8: Vgs, Vds, ip)', [1100 1200 40 60], 3);
sigwire(mdl, dmx, 8, scZ2, 1);  sigwire(mdl, vdsh(4), 1, scZ2, 2);  sigwire(mdl, xpsh(1), 1, scZ2, 3);
for sc = [scZ1 scZ2]
    try
        cfg = get_param(sc, 'ScopeConfiguration');
        cfg.LayoutDimensions = [3 1];
    catch
    end
end

% log: [t VH VX IHV Igrid ILPB ip iLr iM2 phi g1..g8 SOC24 SOC12 SOC48 VdsS2 VdsS4 VdsS6 VdsS8]
mvds = addb('simulink/Signal Routing/Mux', 'Mux Vds', [1340 1100 8 80], 'Inputs', '4');
for q = 1:4, sigwire(mdl, vdsh(q), 1, mvds, q); end
mlog = addb('simulink/Signal Routing/Mux', 'Mux log', [1400 760 8 300], 'Inputs', '15');
sigwire(mdl, clk, 1, mlog, 1);
for q = 1:5, sigwire(mdl, mpsh(q), 1, mlog, q+1); end
for q = 1:3, sigwire(mdl, xpsh(q), 1, mlog, q+6); end
sigwire(mdl, fcn, 2, mlog, 10);
sigwire(mdl, fcn, 1, mlog, 11);
for q = 1:3, sigwire(mdl, socph(q), 1, mlog, 11+q); end
sigwire(mdl, mvds, 1, mlog, 15);
tw = addb('simulink/Sinks/To Workspace', 'mfid_log', [1460 870 80 30], ...
          'VariableName', 'mfid_log', 'SaveFormat', 'Array');

sigwire(mdl, mlog, 1, tw, 1);

%% ================= SOLVER =================
set_param(mdl, 'StopTime', 'tStop', 'SolverType', 'Fixed-step', ...
          'Solver', 'ode1', 'FixedStep', 'dtsim');
trysetp(mdl, 'ReturnWorkspaceOutputs', 'on');
ok = trysetp(SOL, 'UseLocalSolver', 'on');
ok = ok & trysetp(SOL, 'LocalSolverChoice', 'NE_BACKWARD_EULER_ADVANCER');
ok = ok & trysetp(SOL, 'LocalSolverSampleTime', 'dtsim');
trysetp(SOL, 'DoFixedCost', 'on');
trysetp(SOL, 'MaxNonlinIter', '3');
if ~ok
    warning('Could not enable the Simscape local solver; using variable-step ode23t.');
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', 'MaxStep', 'dtsim*4');
end

try
    Simulink.Annotation([mdl '/MFID - MODE is set by run_mfid_simulink.m (1 = G2V, 2 = V2G, 3 = LDC). Relays M, M1, M2, M3 are resistors: 1 mOhm closed, 1 MOhm open.']);
catch
end

% reload the workspace variables automatically if they were cleared
set_param(mdl, 'InitFcn', 'if ~exist(''MODE'',''var'') || ~exist(''SOC_vec'',''var''), mfid_init_ws(1); end');
set_param(mdl, 'Description', ['MFID build ' mfid_build_version()]);
save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);
end

%% ===================== helpers =====================
function p = findlib(lib, name)
% Finds a library block by name. If the requested library is not available
% (e.g. 'fl_lib' missing), the other Simscape libraries are searched too.
libs = {lib, 'fl_lib', 'ee_lib', 'nesl_utility', 'foundation_lib', 'simscape'};
libs = unique(libs, 'stable');
for li = 1:numel(libs)
    try
        p = findlib1(libs{li}, name);
        if ~strcmp(libs{li}, lib)
            fprintf('  (block "%s" taken from %s instead of %s)\n', name, libs{li}, lib);
        end
        return;
    catch
    end
end
error(['Library block "%s" not found. Simscape / Simscape Electrical do not seem to be ' ...
       'installed or licensed in this MATLAB. Check with:  ver simscape   and   ver sps'], name);
end

function p = findlib1(lib, name)
load_system(lib);
ws = warning('off', 'all');  cleanupW = onCleanup(@() warning(ws));   % hide find_system 'Variants' notice
blks = find_system(lib, 'LookUnderMasks', 'all', 'FollowLinks', 'on');
normn = regexprep(blks, '\s+', ' ');
target = regexprep(name, '\s+', ' ');
hit = [];
for pass = 1:2   % first pass: prefer blocks inside an "Electrical" sublibrary
    for q = 1:numel(normn)
        parts = strsplit(normn{q}, '/');
        if strcmp(strtrim(parts{end}), target) && ...
                (pass == 2 || ~strcmp(lib, 'fl_lib') || ~isempty(strfind(normn{q}, 'Electrical')))
            hit = q; break;
        end
    end
    if ~isempty(hit), break; end
end
if isempty(hit)
    error('Library block "%s" not found in %s', name, lib);
end
p = blks{hit};
end

function h = addb(src, name, pos, varargin)
global MFID_MDL
mdl = MFID_MDL;
h = add_block(src, [mdl '/' name], 'MakeNameUnique', 'on', ...
              'Position', [pos(1) pos(2) pos(1)+pos(3) pos(2)+pos(4)]);
for q = 1:2:numel(varargin)
    set_param(h, varargin{q}, varargin{q+1});
end
end

function h = addmos(src, name, pos)
h = addb(src, name, pos);
trysetp(h, 'port_option', 'ee.enum.controlport.ps');   % gate as physical signal
trysetp(h, 'Rds', 'Rds');
trysetp(h, 'Vth', '2');
trysetp(h, 'diode_Vf', '0.4');
trysetp(h, 'diode_param', 'ee.enum.semiconductors.protectionDiode.nodynamics');   % no reverse recovery
end

function h = addbat(src, name, pos, tag)
% Battery (Table-Based): pack = Nser cells in series, Npar in parallel.
% Cell data (OCV and R0 tables, 27 Ah) are the same as in the team's mfid.slx.
h = addb(src, name, pos);
trysetp(h, 'T_dependence', 'simscape.enum.tablebattery.temperature_dependence.no');
trysetp(h, 'prm_dir', 'simscape.enum.tablebattery.prm_dir.noCurrentDirectionality');
trysetp(h, 'SOC_vec', 'SOC_vec');
trysetp(h, 'V0_vec', ['Nser' tag '*V0cell']);
trysetp(h, 'R0_vec', ['Nser' tag '/Npar' tag '*R0cell']);
trysetp(h, 'AH', ['Npar' tag '*AHcell']);
trysetp(h, 'V_range', '[0, inf]');
trysetp(h, 'prm_leak', 'simscape.enum.tablebattery.prm_leak.disabled');
trysetp(h, 'prm_dyn', 'simscape.enum.tablebattery.prm_dyn.off');
trysetp(h, 'prm_fade', 'simscape.enum.tablebattery.prm_fade.disabled');
trysetp(h, 'SOC_port', 'simscape.enum.tablebattery.enable.yes');
trysetp(h, 'thermal_port', 'simscape.enum.thermaleffects.omit');
trysetp(h, 'stateOfCharge_specify', 'on');
trysetp(h, 'stateOfCharge_priority', 'High');
trysetp(h, 'stateOfCharge', ['SOC0_' tag]);
end

function setcap(h, v0)
trysetp(h, 'v_specify', 'on');
trysetp(h, 'v_priority', 'High');
trysetp(h, 'v', v0);
end

function ok = trysetp(h, prm, val)
try
    set_param(h, prm, val); ok = true;
catch err
    warning('MFID:param', 'Could not set %s on %s: %s', prm, getfullname(h), err.message);
    ok = false;
end
end

function p = lc(h, i)
ph = get_param(h, 'PortHandles'); p = ph.LConn(i);
end

function p = rc(h, i)
ph = get_param(h, 'PortHandles'); p = ph.RConn(i);
end

function wire(mdl, p1, p2)
try
    add_line(mdl, p1, p2, 'autorouting', 'smart');
catch
    add_line(mdl, p1, p2);
end
end

function node(mdl, p0, others)
for q = 1:numel(others), wire(mdl, p0, others(q)); end
end

function p = gnd(mdl, src, xy)
h = add_block(src, [mdl '/Ref'], 'MakeNameUnique', 'on', ...
              'Position', [xy(1) xy(2) xy(1)+30 xy(2)+30]);
p = lc(h, 1);
end

function sigwire(mdl, hs, os, hd, id)
phs = get_param(hs, 'PortHandles'); phd = get_param(hd, 'PortHandles');
try
    add_line(mdl, phs.Outport(os), phd.Inport(id), 'autorouting', 'smart');
catch
    add_line(mdl, phs.Outport(os), phd.Inport(id));
end
end

function h = addscope(mdl, name, pos, n)
h = add_block('simulink/Sinks/Scope', [mdl '/' name], 'MakeNameUnique', 'on', ...
              'Position', [pos(1) pos(2) pos(1)+pos(3) pos(2)+pos(4)]);
set_param(h, 'NumInputPorts', num2str(n));
end
