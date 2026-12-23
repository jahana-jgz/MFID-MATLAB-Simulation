%% MFID_CLOSEDLOOP_PROOF  Open loop vs closed loop under a disturbance
%
% Proof that the MFID works as a closed loop. In each mode the converter
% charges its battery at I_ref. At t = 8 ms the source battery voltage steps
% suddenly by 10 % (disturbance). The same test is run twice:
%   OPEN LOOP   : phase shift phi frozen at its normal (pre-disturbance) value
%   CLOSED LOOP : PI controller active (normal operation)
% Open loop -> the charging current falls and stays wrong.
% Closed loop -> the controller detects the error, raises phi by itself and
%                brings the current back to I_ref (zero steady-state error).
%
% Runtime: about 1 minute per mode in MATLAB.

clear; close all; clc;
modes = {'G2V', 'V2G', 'LDC'};
tdist = 8e-3;  fdist = 1.10;                  % disturbance: source voltage +10 % at 8 ms (try 0.95: -5 %)
P0 = mfid_params();
P0.loadType = 'battery';  P0.tSoft = 3e-3;  P0.tStop = 16e-3;
P0.vinStep  = [tdist, fdist];

CL = struct();  OL = struct();  M = struct();
for m = 1:3
    mode = modes{m};
    fprintf('%s: closed loop ... ', mode); tic;
    Rc = mfid_simulate(mode, P0);
    pre = Rc.per.t > tdist - 2e-3 & Rc.per.t <= tdist;
    phi0 = mean(Rc.per.phi(pre));
    fprintf('open loop (phi = %.3f) ... ', phi0);
    P = P0;  P.phiOL = @(t) phi0;
    Ro = mfid_simulate(mode, P);
    fprintf('done (%.0f s)\n', toc);

    Iref = Rc.Iref;
    endw = Rc.per.t > P0.tStop - 2e-3;
    Ic = mean(Rc.per.Iload(endw));  Io = mean(Ro.per.Iload(endw));
    % recovery time of the closed loop (back inside +-2 % of Iref)
    k = find(Rc.per.t > tdist);
    out = abs(Rc.per.Iload(k) - Iref) > 0.02*Iref;
    il = find(out, 1, 'last');
    if isempty(il), trec = 0; else, trec = Rc.per.t(k(min(il+1, numel(k)))) - tdist; end
    M.(mode) = struct('Iref', Iref, 'phi0', phi0, 'phi_cl_end', mean(Rc.per.phi(endw)), ...
                      'I_open', Io, 'I_closed', Ic, 'err_open', (Io - Iref)/Iref*100, ...
                      'err_closed', (Ic - Iref)/Iref*100, 'Ipk_closed', max(abs(Rc.per.Iload(k) - Iref)), 'trec', trec);
    CL.(mode) = struct('t', Rc.per.t, 'I', Rc.per.Iload, 'phi', Rc.per.phi, 'ref', Rc.per.ref, 'tv', Rc.log.t, 'vin', Rc.log.Vin);
    OL.(mode) = struct('t', Ro.per.t, 'I', Ro.per.Iload, 'phi', Ro.per.phi, 'tv', Ro.log.t, 'vin', Ro.log.Vin);
end

%% figure
fig = figure('Name', 'Closed-loop proof', 'Color', 'w', 'Position', [40 40 1250 860]);
for m = 1:3
    mode = modes{m};  c = CL.(mode);  o = OL.(mode);  r = M.(mode);
    sel = c.t > 6e-3;  selo = o.t > 6e-3;
    subplot(3, 3, m);
    plot(o.t(selo)*1e3, o.I(selo), 'r', 'LineWidth', 1.6); hold on;
    plot(c.t(sel)*1e3, c.I(sel), 'b', 'LineWidth', 1.6);
    plot([6 16], r.Iref*[1 1], 'k--');
    plot(tdist*1e3*[1 1], ylim, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
    grid on; xlim([6 16]); ylabel('Charging current (A)');
    title(sprintf('%s: open loop %+.1f %%, closed loop %+.2f %%', mode, r.err_open, r.err_closed));
    if m == 1, legend('open loop (\phi fixed)', 'closed loop (PI)', 'reference I_{ref}', 'Location', 'northeast'); end

    subplot(3, 3, m + 3);
    plot(o.t(selo)*1e3, o.phi(selo), 'r', 'LineWidth', 1.6); hold on;
    plot(c.t(sel)*1e3, c.phi(sel), 'b', 'LineWidth', 1.6);
    grid on; xlim([6 16]); ylabel('Phase shift \phi');
    title(sprintf('\\phi: closed loop %.3f \\rightarrow %.3f, open loop fixed', r.phi0, r.phi_cl_end));

    subplot(3, 3, m + 6);
    sv = c.tv > 6e-3;
    plot(c.tv(sv)*1e3, c.vin(sv), 'k', 'LineWidth', 1.6);
    grid on; xlim([6 16]); ylim([0.95*min(c.vin) 1.05*max(c.vin)]); xlabel('Time (ms)'); ylabel('Source voltage (V)');
    title(sprintf('Disturbance: source voltage %+.0f %% at 8 ms', (fdist-1)*100));
end
print(fig, 'MFID_ClosedLoop_Proof.png', '-dpng', '-r130');

fprintf('\n%-5s %7s %9s %10s %10s %10s %11s %12s\n', 'Mode', 'Iref', 'phi0', 'I open', 'err open', 'I closed', 'err closed', 'recovery');
for m = 1:3
    r = M.(modes{m});
    fprintf('%-5s %7.3f %9.3f %10.3f %9.1f%% %10.3f %10.2f%% %9.2f ms\n', modes{m}, r.Iref, r.phi0, r.I_open, ...
            r.err_open, r.I_closed, r.err_closed, r.trec*1e3);
end
save('-v7', 'mfid_closedloop_proof.mat', 'CL', 'OL', 'M');
fprintf('Figure saved: MFID_ClosedLoop_Proof.png\n');
