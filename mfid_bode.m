%% MFID_BODE  Bode plots of the charging-current control loop (all three modes)
%
% A switching converter cannot be linearised directly, so the small-signal
% model is MEASURED from the switching simulation (mfid_simulate.m):
%   1. closed-loop run          -> operating point (phase shift phi0, current I0)
%   2. open-loop step in phi    -> fit a discrete model  G(z) = dI/dphi
%   3. open-loop sine injection -> measured points of G at several frequencies
%   4. PI controller C(z) from the gains in mfid_params.m
%   5. loop gain L(z) = z^-1 C(z) G(z), closed loop T = L/(1+L),
%      gain margin, phase margin, crossover frequency, bandwidth
%
% No toolbox is needed (frequency responses are evaluated directly).
% Runtime: about 1-2 minutes per mode in MATLAB.

clear; close all; clc;
P0 = mfid_params();
P0.loadType = 'battery';
modes = {'G2V', 'V2G', 'LDC'};
Ts = P0.Ts;
fgrid = logspace(1, log10(0.5/Ts), 600);        % 10 Hz ... 50 kHz (Nyquist)
fsine = [300 1000 3000 10000 25000];            % sine-injection test frequencies (Hz)
dphi  = 0.03;                                   % step / sine amplitude in phase shift

BR = struct();
for m = 1:3
    mode = modes{m};
    fprintf('\n===== %s =====\n', mode);

    %% 1) operating point (closed loop)
    P = P0;  P.tStop = 12e-3;
    R = mfid_simulate(mode, P);
    phi0 = R.phi;  I0 = R.Iload;
    fprintf('operating point: phi0 = %.3f, I0 = %.3f A\n', phi0, I0);

    %% 2) open-loop step: phi0 -> phi0 + dphi at t = 3 ms
    P = P0;  P.tStop = 6e-3;  tst = 3e-3;
    P.phiOL = @(t) phi0 + dphi*(t >= tst);
    R = mfid_simulate(mode, P);
    k  = find(R.per.t > 2.0e-3);                % skip the start-up
    y  = R.per.Iload(k);  u = R.per.phi(k);
    y0 = mean(R.per.Iload(R.per.t > 2.5e-3 & R.per.t <= tst));
    dy = y - y0;  du = u - phi0;
    % ARX model: dy[k] = a*dy[k-1] + b0*du[k] + b1*du[k-1]
    A  = [dy(1:end-1), du(2:end), du(1:end-1)];
    th = A \ dy(2:end);
    a = th(1); b0 = th(2); b1 = th(3);
    Kdc = (b0 + b1)/(1 - a);                    % dc gain (A per unit phase shift)
    tau = -Ts/log(a);                           % equivalent time constant
    fprintf('plant: a = %.4f, b0 = %.3f, b1 = %.3f  ->  Kdc = %.2f A/unit, tau = %.1f us, pole at %.0f Hz\n', ...
            a, b0, b1, Kdc, tau*1e6, 1/(2*pi*tau));
    stepdat.t = R.per.t(k);  stepdat.y = y;  stepdat.u = u;

    %% 3) sine injection (open loop)
    Gm = zeros(size(fsine));
    for q = 1:numel(fsine)
        f  = fsine(q);
        t0 = 2e-3;                               % settle at phi0 first
        Tm = max(4/f, 1e-3);                     % at least 4 cycles / 1 ms of data
        Tm = round(Tm*f)/f;                      % whole number of cycles
        P = P0;  P.tStop = t0 + Tm + 2*Ts;
        P.phiOL = @(t) phi0 + dphi*sin(2*pi*f*(t - t0))*(t >= t0);
        R = mfid_simulate(mode, P);
        % per-period data: phi[k] is used during period k, Iload[k] is its average
        tk  = R.per.t - Ts;                      % start time of each period
        sel = tk >= t0 - 1e-12 & tk < t0 + Tm - 1e-12;
        tk = tk(sel);  yk = R.per.Iload(sel);  uk = R.per.phi(sel);
        ex = exp(-1j*2*pi*f*tk);
        Gm(q) = sum((yk - mean(yk)).*ex) / sum((uk - mean(uk)).*ex);
        fprintf('  sine %6.0f Hz: |G| = %6.2f dB, angle = %7.1f deg\n', f, 20*log10(abs(Gm(q))), angle(Gm(q))*180/pi);
    end

    %% 4)-5) frequency responses
    z  = exp(1j*2*pi*fgrid*Ts);
    G  = (b0 + b1./z) ./ (1 - a./z);            % plant  dI/dphi
    C  = P0.KpI + P0.KiI*Ts ./ (1 - 1./z);      % PI controller
    L  = G .* C ./ z;                           % loop gain (one-period computation delay)
    T  = L ./ (1 + L);                          % closed loop  I/Iref
    zs = exp(1j*2*pi*fsine*Ts);
    Lm = Gm .* (P0.KpI + P0.KiI*Ts ./ (1 - 1./zs)) ./ zs;

    [fc, pm] = mfid_crossover(fgrid, L);
    [fg, gm] = mfid_phasecross(fgrid, L);
    ib = find(20*log10(abs(T)) < -3, 1);
    fbw = NaN; if ~isempty(ib), fbw = fgrid(ib); end
    fprintf('loop: crossover %.0f Hz, phase margin %.1f deg, gain margin %.1f dB (at %.0f Hz), closed-loop bandwidth %.0f Hz\n', ...
            fc, pm, gm, fg, fbw);

    BR.(mode) = struct('phi0', phi0, 'I0', I0, 'a', a, 'b0', b0, 'b1', b1, 'Kdc', Kdc, 'tau', tau, ...
                       'fc', fc, 'pm', pm, 'gm', gm, 'fg', fg, 'fbw', fbw);

    %% figure
    fig = figure('Name', ['Bode - ' mode], 'Color', 'w', 'Position', [60 60 1150 820]);
    subplot(2,2,1);
    semilogx(fgrid, 20*log10(abs(G)), 'b', 'LineWidth', 1.4); hold on;
    semilogx(fsine, 20*log10(abs(Gm)), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
    grid on; ylabel('Magnitude (dB)'); xlim([fgrid(1) fgrid(end)]);
    title(sprintf('%s plant G = \\Delta I / \\Delta\\phi  (K = %.1f A, pole %.0f Hz)', mode, Kdc, 1/(2*pi*tau)));
    legend('fitted model', 'switching simulation (sine injection)', 'Location', 'southwest');
    subplot(2,2,3);
    semilogx(fgrid, mfid_unwrapdeg(G), 'b', 'LineWidth', 1.4); hold on;
    semilogx(fsine, angle(Gm)*180/pi, 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 7);
    grid on; ylabel('Phase (deg)'); xlabel('Frequency (Hz)'); xlim([fgrid(1) fgrid(end)]);

    subplot(2,2,2);
    semilogx(fgrid, 20*log10(abs(L)), 'r', 'LineWidth', 1.4); hold on;
    semilogx(fgrid, 20*log10(abs(T)), 'Color', [0 0.5 0], 'LineWidth', 1.4);
    semilogx(fgrid, 20*log10(abs(C)), 'Color', [0.5 0.5 0.5], 'LineStyle', '--');
    semilogx(fsine, 20*log10(abs(Lm)), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 6);
    plot([fgrid(1) fgrid(end)], [0 0], 'k:');
    grid on; ylabel('Magnitude (dB)'); xlim([fgrid(1) fgrid(end)]);
    title(sprintf('Loop gain L: f_c = %.0f Hz, PM = %.0f deg, GM = %.1f dB', fc, pm, gm));
    legend('loop gain L = z^{-1} C G', 'closed loop T = L/(1+L)', 'PI controller C', 'L from sine injection', ...
           'Location', 'southwest');
    subplot(2,2,4);
    semilogx(fgrid, mfid_unwrapdeg(L), 'r', 'LineWidth', 1.4); hold on;
    semilogx(fgrid, mfid_unwrapdeg(T), 'Color', [0 0.5 0], 'LineWidth', 1.4);
    plot([fgrid(1) fgrid(end)], [-180 -180], 'k:');
    if ~isnan(fc), plot(fc, pm - 180, 'rs', 'MarkerFaceColor', 'r'); end
    grid on; ylabel('Phase (deg)'); xlabel('Frequency (Hz)'); xlim([fgrid(1) fgrid(end)]);
    title(sprintf('Closed-loop bandwidth (-3 dB) = %.0f Hz', fbw));
    print(fig, ['MFID_Bode_' mode '.png'], '-dpng', '-r130');

    %% open-loop step figure (model vs simulation)
    kk = (0:numel(stepdat.y)-1)';
    ymod = zeros(size(kk)); dus = stepdat.u - phi0;
    for i = 2:numel(kk), ymod(i) = a*ymod(i-1) + b0*dus(i) + b1*dus(i-1); end
    BR.(mode).step = stepdat;  BR.(mode).ymod = ymod + y0;
end

%% summary
fprintf('\n%-5s %7s %8s %9s %9s %9s %8s %9s %9s\n', 'Mode', 'phi0', 'K (A)', 'pole Hz', 'fc (Hz)', 'PM (deg)', 'GM (dB)', 'f180 Hz', 'BW (Hz)');
for m = 1:3
    B = BR.(modes{m});
    fprintf('%-5s %7.3f %8.2f %9.0f %9.0f %9.1f %8.1f %9.0f %9.0f\n', modes{m}, B.phi0, B.Kdc, 1/(2*pi*B.tau), ...
            B.fc, B.pm, B.gm, B.fg, B.fbw);
end
save('mfid_bode_results.mat', 'BR');

fig = figure('Name', 'Open-loop step', 'Color', 'w', 'Position', [60 60 1150 420]);
for m = 1:3
    B = BR.(modes{m});
    subplot(1,3,m);
    plot(B.step.t*1e3, B.step.y, 'b', 'LineWidth', 1.3); hold on;
    plot(B.step.t*1e3, B.ymod, 'r--', 'LineWidth', 1.3); grid on;
    xlabel('Time (ms)'); ylabel('Charging current (A)');
    title(sprintf('%s: \\phi %.3f \\rightarrow %.3f at 3 ms', modes{m}, B.phi0, B.phi0 + dphi));
    legend('switching simulation', 'fitted model', 'Location', 'southeast');
end
print(fig, 'MFID_OpenLoop_Step.png', '-dpng', '-r130');
fprintf('Figures saved: MFID_Bode_<mode>.png, MFID_OpenLoop_Step.png\n');

