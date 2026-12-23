function [rel, mgr, st] = mfid_mode_mgr_fcn(t, scen, meas, soc, A)
%#codegen
% MFID MODE MANAGER (supervisory controller, like the VCU/BMS of a vehicle)
%
% 1) Decides the wanted mode from the vehicle signals:
%      ignition ON                          -> LDC (3)  driving: HVB feeds 12 V loads
%      plugged in + V2G request + SOC48 ok  -> V2G (2)  car feeds the grid
%      plugged in + SOC48 < max             -> G2V (1)  charge the HVB
%      parked, unplugged, 12 V battery low  -> LDC (3)
%      otherwise                            -> IDLE (0)
% 2) Changes mode safely, like a real charger:
%      RUN -> RAMP DOWN -> STOP (gates off, wait for zero current)
%          -> OPEN (all relays open) -> PRECHARGE (C1/C2 through resistor)
%          -> CLOSE (relays of new mode) -> RUN (soft start)
%    Relays are only switched with zero current.
%
% Inputs
%   scen : [ignition; plug_in; v2g_request]
%   meas : [VH; VX; IHV; Igrid; ILPB]
%   soc  : [SOC24; SOC12; SOC48]  (0..1)
%   A    : [Iref1 Iref2 Iref3 OCV24 OCV12 SOC48min SOC48max SOC12min ...
%           tSoft tRamp tWait tRelay I0 Vtol tPreMax]
% Outputs
%   rel  : relay commands [Ma; Ma_pre; Mb; Mb_pre; M1; M2; M3] (1 = closed)
%   mgr  : [MODE; EN; Iref_now] for the converter controller
%   st   : [state; wanted mode; active mode]
%          state: 0 IDLE, 1 RUN, 2 RAMP DOWN, 3 STOP, 4 OPEN, 5 PRECHARGE, 6 CLOSE

persistent state tst m tgt i0
if isempty(state)
    state = 0; tst = 0; m = 0; tgt = 0; i0 = 0;
end

Iref = A(1:3); OCV24 = A(4); OCV12 = A(5);
SOC48min = A(6); SOC48max = A(7); SOC12min = A(8);
tSoft = A(9); tRamp = A(10); tWait = A(11); tRelay = A(12);
I0 = A(13); Vtol = A(14); tPreMax = A(15);

ign = scen(1) > 0.5; plug = scen(2) > 0.5; v2g = scen(3) > 0.5;

% ---------- 1) wanted mode ----------
if ign
    d = 3;
elseif plug && v2g && soc(3) > SOC48min
    d = 2;
elseif plug && soc(3) < SOC48max
    d = 1;
elseif soc(2) < SOC12min
    d = 3;
else
    d = 0;
end

% relay table (slide 6):   M side (1 = a, 2 = b), M1, M2, M3
TAB = [1 1 0 1;    % G2V
       1 0 1 1;    % V2G
       2 1 1 0];   % LDC

rel = zeros(7, 1); EN = 0; Inow = 0; mode_out = 0;
dt = t - tst;

% ---------- 2) state machine ----------
switch state
    case 0  % IDLE: everything off
        if d ~= 0
            tgt = d; state = 5; tst = t;
        end
    case 1  % RUN
        EN = 1; mode_out = m;
        Inow = Iref(m)*min(dt/tSoft, 1);
        if d ~= m
            tgt = d; i0 = Inow; state = 2; tst = t;
        end
    case 2  % RAMP DOWN the current reference
        EN = 1; mode_out = m;
        Inow = i0*max(1 - dt/tRamp, 0);
        if dt >= tRamp, state = 3; tst = t; end
    case 3  % STOP: gates off, wait until the battery currents are zero
        mode_out = m;
        zeroI = abs(meas(3)) < I0 && abs(meas(4)) < I0 && abs(meas(5)) < I0;
        if (dt >= tWait && zeroI) || dt >= tPreMax     % timeout as a safety net
            state = 4; tst = t; m = 0;
        end
    case 4  % OPEN: all relays open
        tgt = d;
        if dt >= tRelay
            if tgt == 0, state = 0; else, state = 5; end
            tst = t;
        end
    case 5  % PRECHARGE C1/C2 through the precharge resistor of the new side
        side = TAB(tgt, 1);
        if side == 1, Vb = OCV24; else, Vb = OCV12; end
        if abs(meas(2) - Vb) < Vtol || dt >= tPreMax
            state = 6; tst = t;
        end
    case 6  % CLOSE the main relays of the new mode
        if dt >= tRelay
            m = tgt; state = 1; tst = t;
        end
end

% ---------- relay outputs for the (new) state ----------
if state == 1 || state == 2 || state == 3
    k = m;  if k == 0, k = tgt; end
    rel(2*TAB(k,1) - 1) = 1;            % Ma or Mb
    rel(5) = TAB(k,2); rel(6) = TAB(k,3); rel(7) = TAB(k,4);
elseif state == 5
    rel(2*TAB(tgt,1)) = 1;              % precharge relay only
elseif state == 6
    rel(2*TAB(tgt,1) - 1) = 1;          % main relay (precharge still closed)
    rel(2*TAB(tgt,1)) = 1;
    rel(5) = TAB(tgt,2); rel(6) = TAB(tgt,3); rel(7) = TAB(tgt,4);
end

mgr = [mode_out; EN; Inow];
st  = [state; d; m];
end
