function R = mfid_simulate(mode, P)
% MFID_SIMULATE  Switched-circuit time-domain simulation of the MFID in one
% operating mode: 'G2V', 'V2G' or 'LDC'.
%
% Model (per mode, as in paper Figs. 3, 5, 8 and 10):
%   * Active bridge : phase-shift full bridge with dead time. During dead
%     time each leg voltage is set by the body diode (current direction).
%   * Transformer   : ideal, with the winding selected by the relays,
%                     series leakage Llk (Np side) + Lr (LV side), and
%                     magnetizing inductance Lm on the source side.
%   * Rectifier     : G2V -> back-side full bridge (synchronous rectifier)
%                     V2G / LDC -> middle-side leg + C1/C2 voltage doubler.
%                     Synchronous rectifiers are modelled as ideal diodes
%                     with on-resistance (same conduction intervals).
%   * Load          : P.loadType = 'R'       resistor sized for P.Pout
%                     P.loadType = 'battery' battery (Voc + R0)
%   * Control       : PI -> phase shift, updated every Ts, soft-start ramp.
%                     'R' regulates output voltage, 'battery' regulates the
%                     mean charging current Iref = Pout/Vbat.
%
% All load-side quantities are referred to the load-side winding.

mode = upper(mode);
rel  = P.relay.(mode);
[Nsrc, Nld, desc] = winding_from_relays(rel, P);

switch mode
    case 'G2V'   % 24 V DC link -> 48 V HVB
        Vin = P.Vdc;  Vref = P.VH;  Lsrc = P.Lr;  Lld = P.Llk;
        rect = 'FB';  Cout = P.CoH;
        Lm_src = P.Lm*(Nsrc/P.Np)^2;
        Rsw = 2*P.Ron_LV*(Nld/Nsrc)^2 + 2*P.Ron_HV;
    case 'V2G'   % 48 V HVB -> 24 V DC link (grid side)
        Vin = P.VH;   Vref = P.Vdc; Lsrc = P.Llk; Lld = 0;
        rect = 'VD';  Cout = P.Cdc;
        Lm_src = P.Lm;
        Rsw = 2*P.Ron_HV*(Nld/Nsrc)^2 + P.Ron_LV;
    case 'LDC'   % 48 V HVB -> 12 V LVB
        Vin = P.VH;   Vref = P.VL;  Lsrc = P.Llk; Lld = P.Lr;
        rect = 'VD';  Cout = P.Cdc;
        Lm_src = P.Lm;
        Rsw = 2*P.Ron_HV*(Nld/Nsrc)^2 + P.Ron_LV;
    otherwise
        error('mode must be G2V, V2G or LDC');
end
if isfield(P, 'bulkCaps') && ~P.bulkCaps
    Cout = 0;                      % no Cdc / Co: the battery sits directly on the output node
end
k     = Nld/Nsrc;                 % voltage ratio source -> load winding
L     = Lsrc*k^2 + Lld;           % total series inductance, load-referred
Rload = Vref^2/P.Pout;
isBat = strcmpi(P.loadType, 'battery');
if isBat
    Vin  = P.Vsrc.(mode);           % source is also a battery (OCV)
    Vbat = P.Vbat.(mode);
    if isstruct(P.Rbat), Rbat = P.Rbat.(mode); else, Rbat = P.Rbat; end
    Iref = P.Pout/Vbat;   Kp = P.KpI; Ki = P.KiI;
else
    Vbat = 0; Rbat = 1; Iref = 0; Kp = P.Kp; Ki = P.Ki;
end
C1 = P.C1; C2 = P.C2;

%% Time base
dt = P.dt; Ts = P.Ts; td = P.td;
Nstep  = round(P.tStop/dt);
Nper   = round(Ts/dt);
Nperiods = floor(Nstep/Nper);
dec    = 20;                      % decimation for long traces
Nlog   = floor(Nstep/dec);

%% States
i  = 0;            % series inductor current, load-referred (A)
im = 0;            % magnetizing current, source side (A)
Vo = Vbat;         % output voltage (V) (battery: starts at its OCV)
Vc1 = Vo/2;        % C1 voltage (VD rectifier only)
vA = 0; vB = 0;    % leg voltages (held during dead time if i = 0)

%% Controller
phi = 0; integ = 0;

%% Logs
lg.t   = zeros(Nlog,1); lg.Vo = lg.t; lg.Iin = lg.t; lg.Iout = lg.t; lg.Vin = lg.t;
pp.t   = zeros(Nperiods,1); pp.Vo = pp.t; pp.Iin = pp.t; pp.Iout = pp.t; pp.phi = pp.t; pp.ref = pp.t; refNow = 0;
% high-resolution capture of the last 3 switching periods
Ncap = 3*Nper; cap0 = Nstep - Ncap;
cp.t = zeros(Ncap,1); cp.vs = cp.t; cp.isrc = cp.t; cp.iw = cp.t; cp.vrect = cp.t;
cp.g = zeros(Ncap,4); cp.Vc1 = cp.t; cp.im = cp.t; cp.vA = cp.t; cp.vB = cp.t; cp.Vin = cp.t;

accIin = 0; accIout = 0; accVo = 0; accIL = 0; ILavg = 0; ilog = 0; iper = 0;
pp.Iload = pp.t;

% output source seen by a capacitor-less full-bridge rectifier
if isBat, Vb0 = Vbat; Rx0 = Rbat; else, Vb0 = 0; Rx0 = Rload; end
if strcmp(rect, 'FB') && Cout == 0, Rx = Rx0; else, Rx = 0; end
Vin0 = Vin;  hasVstep = isfield(P, 'vinStep') && ~isempty(P.vinStep);
for n = 0:Nstep-1
    t  = n*dt;
    % optional disturbance: source voltage step  P.vinStep = [t_step, factor]
    if hasVstep
        if t >= P.vinStep(1), Vin = Vin0*P.vinStep(2); else, Vin = Vin0; end
    end
    tp = mod(n, Nper)*dt;              % time inside switching period

    %% ---- digital PI, once per period ----
    if mod(n, Nper) == 0
        if n > 0
            iper = iper + 1;
            pp.t(iper) = t; pp.Vo(iper) = accVo/Nper; pp.Iin(iper) = accIin/Nper;
            pp.Iout(iper) = accIout/Nper; pp.phi(iper) = phi;
            ILavg = accIL/Nper; pp.Iload(iper) = ILavg;
            accIin = 0; accIout = 0; accVo = 0; accIL = 0;
        end
        ramp = min(t/P.tSoft, 1);
        % optional reference step: P.refStep = [t_step, fraction before the step]
        if isfield(P, 'refStep') && ~isempty(P.refStep) && t < P.refStep(1)
            ramp = ramp*P.refStep(2);
        end
        if iper > 0, pp.ref(iper) = refNow; end
        if isBat
            refNow = Iref*ramp;
            e = refNow - ILavg;        % current loop (battery charging)
        else
            refNow = Vref*ramp;
            e = refNow - Vo;           % voltage loop
        end
        if isfield(P, 'phiOL') && ~isempty(P.phiOL)
            phi = P.phiOL(t);          % open-loop test: phase shift given as a function of time
        else
            integ = integ + Ki*e*Ts;
            integ = min(max(integ, P.phiMin), P.phiMax);   % anti-windup
            phi = min(max(Kp*e + integ, P.phiMin), P.phiMax);
        end
    end

    %% ---- gate signals (phase shift + dead time) ----
    theta = phi*Ts/2;                  % active interval per half period
    % leg A (leading): upper ON in [td, Ts/2), lower ON in [Ts/2+td, Ts)
    gA_up = (tp >= td) && (tp < Ts/2);
    gA_lo = (tp >= Ts/2 + td);
    % leg B (lagging): same pattern delayed by theta
    tpb = mod(tp - theta, Ts);
    gB_up = (tpb >= td) && (tpb < Ts/2);
    gB_lo = (tpb >= Ts/2 + td);

    % source-side current leaving leg A
    isrc = i*k + im;
    if gA_up, vA = Vin; elseif gA_lo, vA = 0;
    elseif isrc > 0, vA = 0; elseif isrc < 0, vA = Vin; end
    if gB_up, vB = Vin; elseif gB_lo, vB = 0;
    elseif isrc > 0, vB = Vin; elseif isrc < 0, vB = 0; end
    vs   = vA - vB;
    vref = vs*k;                       % source voltage referred to load winding

    %% ---- rectifier (ideal diode / synchronous rectifier) ----
    if strcmp(rect, 'FB') && Cout == 0
        vp = Vb0; vn = -Vb0;           % no output capacitor: battery OCV is the threshold
    elseif strcmp(rect, 'FB')
        vp = Vo; vn = -Vo;             % conduction thresholds
    else
        vp = Vc1; vn = -(Vo - Vc1);
    end
    if i > 0
        vrect = vp;
    elseif i < 0
        vrect = vn;
    elseif vref > vp
        vrect = vp;
    elseif vref < vn
        vrect = vn;
    else
        vrect = vref;                  % blocked, current stays zero
    end
    di = (vref - vrect - (Rsw + Rx)*i)/L;
    inew = i + di*dt;
    if (i > 0 && inew < 0) || (i < 0 && inew > 0), inew = 0; end
    ia = 0.5*(i + inew);               % trapezoidal current for this step

    %% ---- output network ----
    if isBat
        iload = (Vo - Vbat)/Rbat;
    else
        iload = Vo/Rload;
    end
    if strcmp(rect, 'FB') && Cout == 0
        Vo = Vb0 + Rx*abs(ia);  iload = abs(ia);  iout = abs(ia);
    elseif strcmp(rect, 'FB')
        dVo = (abs(ia) - iload)/Cout;
        Vo  = Vo + dVo*dt;
        iout = abs(ia);
    else
        % doubler: inject i at top rail (i>0) or bottom rail (i<0), -i at mid
        Itop = max(ia, 0);
        A = [-C1, C2; C1 + Cout, Cout];
        x = A \ [-ia; Itop - iload];
        Vc1 = Vc1 + x(1)*dt;
        Vo  = Vo  + (x(1) + x(2))*dt;
        iout = iload + Cout*(x(1)+x(2));       % current into the LV node
    end
    imn = im + vs/Lm_src*dt;
    is_a = ia*k + 0.5*(im + imn);
    iin = is_a*(vA - vB)/Vin;                  % current drawn from source
    im = imn;
    i = inew;

    %% ---- logging ----
    accIin = accIin + iin; accIout = accIout + iout; accVo = accVo + Vo; accIL = accIL + iload;
    if mod(n, dec) == 0 && ilog < Nlog
        ilog = ilog + 1;
        lg.t(ilog) = t; lg.Vo(ilog) = Vo; lg.Iin(ilog) = iin;
        lg.Iout(ilog) = iout; lg.Vin(ilog) = Vin;
    end
    if n >= cap0
        c = n - cap0 + 1;
        cp.t(c) = t; cp.vs(c) = vs; cp.isrc(c) = isrc; cp.iw(c) = i;
        cp.vrect(c) = vrect; cp.g(c,:) = [gA_up gA_lo gB_up gB_lo];
        cp.Vc1(c) = Vc1; cp.im(c) = im;
        cp.vA(c) = vA; cp.vB(c) = vB; cp.Vin(c) = Vin;
    end
end

%% trim unfilled entries
f = fieldnames(pp); for q = 1:numel(f), pp.(f{q}) = pp.(f{q})(1:iper); end
f = fieldnames(lg); for q = 1:numel(f), lg.(f{q}) = lg.(f{q})(1:ilog); end

%% ---- steady-state metrics (last 20 % of run) ----
sel = pp.t > 0.8*P.tStop;
R.mode = mode; R.desc = desc; R.relay = rel;
R.Vin = Vin; R.Vref = Vref; R.Rload = Rload; R.k = k; R.L = L;
R.Vo   = mean(pp.Vo(sel));
R.Iin  = mean(pp.Iin(sel));
R.Pin  = Vin*R.Iin;
R.Iload = mean(pp.Iload(sel));
R.Pout = R.Vo*R.Iload;
R.isBat = isBat; R.Iref = Iref;
R.eff  = R.Pout/R.Pin*100;
R.phi  = mean(pp.phi(sel));
selc   = lg.t > 0.8*P.tStop;
R.ripple = max(lg.Vo(selc)) - min(lg.Vo(selc));
R.ipk  = max(abs(cp.isrc));
R.log = lg; R.per = pp; R.cap = cp;
end

function [Nsrc, Nld, desc] = winding_from_relays(rel, P)
% Decide which transformer winding the relays connect (Fig. 1 / Fig. 2).
if rel.M3 && rel.M1 && ~rel.M2
    Nsrc = P.Ns + P.Nt; Nld = P.Np; desc = '(Ns+Nt):Np, LV bridge -> HVB';
elseif rel.M3 && rel.M2 && ~rel.M1
    Nsrc = P.Np; Nld = P.Nt; desc = 'Np:Nt, HVB -> DC link (doubler)';
elseif ~rel.M3 && rel.M1 && rel.M2
    Nsrc = P.Np; Nld = P.Ns; desc = 'Np:Ns, HVB -> LVB (doubler)';
else
    error('Invalid relay combination');
end
end
