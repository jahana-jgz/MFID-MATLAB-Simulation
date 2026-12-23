%% MFID_MY_PLOTS  Plot your own graphs from the Simulink circuit (no Scopes)
%
% Method 1 : the To Workspace log "mfid_log" (25 signals, already in the model)
% Method 2 : Simscape logging - ANY current/voltage of ANY component
%            (MOSFETs, C1/C2, transformer, relays...) without adding sensors
%
% Run it after setting MODE below. Figures are saved as PNG (300 dpi) for
% your report.

clear; close all; clc;
mdl  = 'mfid_simulink';
MODE = 3;                         % 1 = G2V, 2 = V2G, 3 = LDC

%% ---- run the model (also switches on Simscape logging) -----------------
load_system(mdl);
S = mfid_sim_setup(MODE);
fn = fieldnames(S);
for q = 1:numel(fn), assignin('base', fn{q}, S.(fn{q})); end
set_param(mdl, 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog');
out = sim(mdl);

%% ============ METHOD 1: signals from the To Workspace log ================
Lg = out.get('mfid_log');
if ndims(Lg) == 3, Lg = reshape(Lg, size(Lg,1)*size(Lg,2), size(Lg,3)).'; end
if size(Lg,1) < size(Lg,2), Lg = Lg.'; end   % make it N x (21 or 25)
% columns: 1 t | 2 VH | 3 VX | 4 IHV | 5 Igrid | 6 ILPB | 7 ip | 8 iLr | 9 iM2
%          10 phi | 11-18 g1..g8 | 19 SOC24 | 20 SOC12 | 21 SOC48
%          22-25 Vds of S2, S4, S6, S8 (v8 model)
t    = Lg(:,1);      tm = t*1e3;          % time in ms
VH   = Lg(:,2);  VX = Lg(:,3);
IHV  = Lg(:,4);  Igrid = Lg(:,5);  ILPB = Lg(:,6);
ip   = Lg(:,7);  iLr = Lg(:,8);  iM2 = Lg(:,9);
phi  = Lg(:,10); g = Lg(:,11:18);

switch MODE                         % pick the right signals for the mode
    case 1, Vo = VH; Io = IHV;  Vin = VX; Iin = -Igrid; gs = g(:,1:4);
    case 2, Vo = VX; Io = Igrid; Vin = VH; Iin = -IHV;  gs = g(:,5:8);
    otherwise, Vo = VX; Io = ILPB; Vin = VH; Iin = -IHV; gs = g(:,5:8);
end
w     = round(S.Ts/S.dtsim);        % samples per switching period
Ioavg = movmean(Io, w);             % 1-period average (removes ripple)
Pin   = movmean(Vin.*Iin, w);  Pout = movmean(Vo.*Io, w);

% --- Figure A: charging current and phase shift (closed-loop action) ---
f1 = figure('Color','w','Position',[50 50 900 600]);
subplot(2,1,1);
plot(tm, Io, 'Color',[0.75 0.85 1]); hold on;
plot(tm, Ioavg, 'b', 'LineWidth', 1.6);
yline(S.Iref, 'r--', 'I_{ref}', 'LineWidth', 1.2);
grid on; ylabel('Charging current (A)');
legend('instantaneous','1-period average','reference','Location','southeast');
title([S.mode_name ' - charging current']);
subplot(2,1,2);
plot(tm, phi, 'k', 'LineWidth', 1.4); grid on;
xlabel('Time (ms)'); ylabel('\phi'); title('Phase shift set by the PI controller');
exportgraphics(f1, ['A_current_phi_' S.mode_name '.png'], 'Resolution', 300);

% --- Figure B: input / output power and efficiency ---
f2 = figure('Color','w','Position',[80 80 900 450]);
plot(tm, Pin, 'LineWidth', 1.4); hold on; plot(tm, Pout, 'LineWidth', 1.4);
grid on; xlabel('Time (ms)'); ylabel('Power (W)');
sel = t > 0.8*t(end);
title(sprintf('%s: P_{in} = %.1f W, P_{out} = %.1f W, \\eta = %.1f %%', S.mode_name, ...
      mean(Pin(sel)), mean(Pout(sel)), 100*mean(Pout(sel))/mean(Pin(sel))));
legend('P_{in}','P_{out}','Location','southeast');
exportgraphics(f2, ['B_power_' S.mode_name '.png'], 'Resolution', 300);

% --- Figure C: zoom on 3 switching periods: gates + transformer currents ---
z  = t >= t(end) - 3*S.Ts;   tz = (t(z) - t(find(z,1)))*1e6;   % in us
f3 = figure('Color','w','Position',[110 110 900 650]);
names = {'leg A high','leg A low','leg B high','leg B low'};
for k = 1:4
    subplot(6,1,k); stairs(tz, gs(z,k)*15, 'LineWidth', 1.3); ylim([-2 17]);
    ylabel(names{k}); grid on; set(gca,'XTickLabel',[]);
end
subplot(6,1,5:6);
plot(tz, ip(z), 'LineWidth', 1.3); hold on; plot(tz, iLr(z), 'LineWidth', 1.3);
plot(tz, iM2(z), 'LineWidth', 1.3); grid on;
xlabel('Time (\mus)'); ylabel('Current (A)'); legend('i_p','i_{Lr}','i_{M2}');
sgtitle([S.mode_name ' - gate pulses and transformer currents']);
exportgraphics(f3, ['C_gates_currents_' S.mode_name '.png'], 'Resolution', 300);

% --- Figure D: battery voltage ripple (no Cdc / Co) and its spectrum ---
f4 = figure('Color','w','Position',[140 140 900 500]);
vz = Vo(sel);  tv = t(sel);
subplot(1,2,1); plot((tv - tv(1))*1e6, vz, 'LineWidth', 1.2); grid on;
xlim([0 50]); xlabel('Time (\mus)'); ylabel('V_{battery} (V)');
title(sprintf('Ripple %.2f V p-p', max(vz) - min(vz)));
N = numel(vz);  Y = abs(fft(vz - mean(vz)))/N*2;  fax = (0:N-1)/(N*S.dtsim);
subplot(1,2,2); stem(fax(1:floor(N/2))/1e3, Y(1:floor(N/2)), '.'); grid on;
xlim([0 1000]); xlabel('Frequency (kHz)'); ylabel('Amplitude (V)');
title('Ripple spectrum (FFT)');
exportgraphics(f4, ['D_ripple_' S.mode_name '.png'], 'Resolution', 300);

%% ============ METHOD 2: Simscape logging (any component) =================
% Every Simscape block now logs its variables. Open the browser to see them:
%   sscexplore(out.simlog)
% Click a block -> variable -> "plot". To use it in code:
L = out.simlog;
C1v = L.C1.vc.series;                % voltage of capacitor C1
C2v = L.C2.vc.series;                % voltage of capacitor C2
f5 = figure('Color','w','Position',[170 170 900 450]);
plot(C1v.time*1e3, C1v.values('V'), 'LineWidth', 1.3); hold on;
plot(C2v.time*1e3, C2v.values('V'), 'LineWidth', 1.3); grid on;
xlabel('Time (ms)'); ylabel('Voltage (V)'); legend('v_{C1}','v_{C2}');
title([S.mode_name ' - auxiliary capacitor voltages (from Simscape log)']);
exportgraphics(f5, ['E_C1C2_' S.mode_name '.png'], 'Resolution', 300);

% A MOSFET current: the variable names depend on the MOSFET block version,
% so list them first and pick one, e.g.
%   L.S5.print            (shows the tree under S5)
%   x = L.S5.i.series;  plot(x.time, x.values('A'))
