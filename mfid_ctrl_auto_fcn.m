function [g, phi_out, yavg] = mfid_ctrl_auto_fcn(t, meas, prm, mgr)
%#codegen
% Converter controller for the automatic-mode model.
%   meas : [VH; VX; IHV; Igrid; ILPB]
%   prm  : [Kp Ki phiMin phiMax Ts td]
%   mgr  : [MODE; EN; Iref] from the mode manager (Iref already ramped)
%   g    : gates S1..S8 (0/1)
% PI on the period-average of the charging current of the active mode.
% When EN = 0 all gates are off and the PI is reset.

persistent integ phi acc nacc kper yv
if isempty(integ)
    integ = 0; phi = 0; acc = 0; nacc = 0; kper = -1; yv = 0;
end
Kp = prm(1); Ki = prm(2); phiMin = prm(3); phiMax = prm(4); Ts = prm(5); td = prm(6);
MODE = mgr(1); EN = mgr(2); ref = mgr(3);

if MODE == 1
    y = meas(3);          % G2V: current into the 48 V HVB
elseif MODE == 2
    y = meas(4);          % V2G: current into the 24 V battery
elseif MODE == 3
    y = meas(5);          % LDC: current into the 12 V LPB
else
    y = 0;
end

g = zeros(8, 1);
if EN < 0.5 || MODE < 0.5
    integ = 0; phi = 0; acc = 0; nacc = 0; yv = 0;
    kper = floor(t/Ts + 1e-9);
    phi_out = 0; yavg = 0;
    return;
end

k = floor(t/Ts + 1e-9);
if k ~= kper
    if nacc > 0, yv = acc/nacc; end
    acc = 0; nacc = 0; kper = k;
    e = ref - yv;
    integ = min(max(integ + Ki*e*Ts, phiMin), phiMax);
    phi = min(max(Kp*e + integ, phiMin), phiMax);
end
acc = acc + y; nacc = nacc + 1;

tp = t - k*Ts; if tp < 0, tp = 0; end
theta = phi*Ts/2;
aU = (tp >= td) && (tp < Ts/2);
aL = (tp >= Ts/2 + td);
tpb = tp - theta; if tpb < 0, tpb = tpb + Ts; end
bU = (tpb >= td) && (tpb < Ts/2);
bL = (tpb >= Ts/2 + td);
if MODE == 1
    g(1) = aU; g(2) = aL; g(3) = bU; g(4) = bL;
else
    g(5) = aU; g(6) = aL; g(7) = bU; g(8) = bL;
end
phi_out = phi; yavg = yv;
end
