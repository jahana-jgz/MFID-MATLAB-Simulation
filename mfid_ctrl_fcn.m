function [g, phi_out, yavg] = mfid_ctrl_fcn(t, meas, prm)
%#codegen
% MFID controller + gate generator (code of the MATLAB Function block).
%   t    : simulation time (s)
%   meas : [VH; VX; IHV; Igrid; ILVB]   (V, V, A, A, A)
%   prm  : CTRL vector from mfid_sim_setup
%   g    : gate signals [S1..S8] (0/1)
%   phi  : phase shift (fraction of half period)
% Digital PI, updated once per switching period on the period-average of the
% measured variable, with a soft-start ramp on the reference.

persistent integ phi acc nacc kper yv
if isempty(integ)
    integ = 0; phi = 0; acc = 0; nacc = 0; kper = -1; yv = 0;
end

MODE = prm(1); Vref = prm(2); Iref = prm(3); isBat = prm(4);
Kp = prm(5); Ki = prm(6); phiMin = prm(7); phiMax = prm(8);
tSoft = prm(9); Ts = prm(10); td = prm(11);

% measured variable for this mode
if MODE == 1
    v = meas(1); ii = meas(3);        % G2V: 48 V side
elseif MODE == 2
    v = meas(2); ii = meas(4);        % V2G: 24 V DC link
else
    v = meas(2); ii = meas(5);        % LDC: 12 V LPB
end
if isBat > 0.5
    y = ii; ref = Iref;
else
    y = v;  ref = Vref;
end

% ---- PI update at the start of every switching period ----
k = floor(t/Ts + 1e-9);
if k ~= kper
    if nacc > 0
        yv = acc/nacc;
    end
    acc = 0; nacc = 0; kper = k;
    ramp = min(t/tSoft, 1);
    e = ref*ramp - yv;
    integ = min(max(integ + Ki*e*Ts, phiMin), phiMax);   % anti-windup
    phi = min(max(Kp*e + integ, phiMin), phiMax);
end
acc = acc + y; nacc = nacc + 1;

% ---- phase-shift gates with dead time ----
tp = t - k*Ts;
if tp < 0, tp = 0; end
theta = phi*Ts/2;
aU = (tp >= td) && (tp < Ts/2);
aL = (tp >= Ts/2 + td);
tpb = tp - theta;
if tpb < 0, tpb = tpb + Ts; end
bU = (tpb >= td) && (tpb < Ts/2);
bL = (tpb >= Ts/2 + td);

g = zeros(8, 1);
if MODE == 1          % G2V: middle-side bridge active (S1/S2 lead, S3/S4 lag)
    g(1) = aU; g(2) = aL; g(3) = bU; g(4) = bL;
else                  % V2G, LDC: back-side bridge active (S5/S6 lead, S7/S8 lag)
    g(5) = aU; g(6) = aL; g(7) = bU; g(8) = bL;
end
% all other switches stay OFF and conduct through their body diodes
% (diode bridge in G2V, voltage-doubler leg in V2G/LDC)

phi_out = phi;
yavg = yv;
end
