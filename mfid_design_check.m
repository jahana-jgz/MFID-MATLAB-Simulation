function D = mfid_design_check(P, verbose)
% MFID_DESIGN_CHECK  Evaluates the design equations of the paper for the
% chosen parameters: turns-ratio conditions (6)-(8), auxiliary capacitor
% (16) and minimum dead time (23)-(25).
if nargin < 2, verbose = true; end

Np = P.Np; Ns = P.Ns; Nt = P.Nt;

%% Turns-ratio conditions (6)-(8)
D.VH_max_G2V  = Np/(Ns+Nt)*P.Vdc;      % max HVB voltage reachable in G2V
D.Vdc_max_V2G = 2*Nt/Np*P.VH;          % max DC-link voltage in V2G
D.VL_max_LDC  = 2*Ns/Np*P.VH;          % max LVB voltage in LDC
D.ok6 = D.VH_max_G2V  >= P.VH;
D.ok7 = D.Vdc_max_V2G >= P.Vdc;
D.ok8 = D.VL_max_LDC  >= P.VL;

%% Auxiliary capacitors (16)
n   = Np/Ns;
Leq = P.Lr + P.Llk/n^2;
D.Leq_LDC = Leq;
D.C1 = 1/(8*pi^2*Leq*P.fr^2);

%% Minimum dead time (23)-(25)
Lm = P.Lm; Llk = P.Llk; Lr = P.Lr; Coss = P.Coss; Cj = P.Cj; C1 = P.C1;
n1 = (Ns+Nt)/Np;  n2 = Np/Nt;
CA = C1*Cj/(C1+Cj);  CB = C1*Coss/(C1+Coss);

a = Coss*(Lm+Llk) + 2*Cj*(Lr+n1^2*Lm);
b = 8*Cj*Coss*(Lr*Llk + n1^2*Lm*Llk + Lm*Lr);
d = 4*Cj*Coss*(Lr*Llk + n1^2*Lm*Llk + Lr*Lm);
w_G2V = sqrt((a + sqrt(a^2 - b))/d);

a = 2*Coss*(Lm+Llk) + 2*Lm*CB/n2^2;
b = 16*Coss*CB/n2^2*Lm*Llk;
d = 8*Coss*CB*Lm*Llk/n2^2;
w_V2G = sqrt((a + sqrt(a^2 - b))/d);

K = n^2*Lm*Lr + Lm*Llk + n^2*Lr*Llk;
a = 2*Coss*(Lm+Llk) + 2*CA/n^2*(Lm + n^2*Lr);
b = 16*Coss*CA/n^2*K;
d = 8*Coss*CA/n^2*K;
w_LDC = sqrt((a + sqrt(a^2 - b))/d);

D.dt_min = pi./(2*[w_G2V w_V2G w_LDC]);   % [G2V V2G LDC] (s)

if verbose
    fprintf('\n===== MFID design check =====\n');
    fprintf('Turns ratio Np:Ns:Nt = %g:%g:%g\n', Np, Ns, Nt);
    fprintf(' (6) G2V : Np/(Ns+Nt)*Vdc = %6.2f V  >= VH  = %g V  -> %s\n', D.VH_max_G2V,  P.VH,  pf(D.ok6));
    fprintf(' (7) V2G : 2*Nt/Np*VH     = %6.2f V  >= Vdc = %g V  -> %s\n', D.Vdc_max_V2G, P.Vdc, pf(D.ok7));
    fprintf(' (8) LDC : 2*Ns/Np*VH     = %6.2f V  >= VL  = %g V  -> %s\n', D.VL_max_LDC,  P.VL,  pf(D.ok8));
    fprintf('Eq (16): Leq = Lr + Llk/n^2 = %.3f uH,  C1 = C2 = %.2f uF  (fr = %.1f kHz)\n', ...
            Leq*1e6, D.C1*1e6, P.fr/1e3);
    fprintf('Eqs (23)-(25) minimum dead time: G2V %.0f ns, V2G %.0f ns, LDC %.0f ns\n', D.dt_min*1e9);
    fprintf('Dead time used: %.0f ns\n', P.td*1e9);
    fprintf('=============================\n\n');
end
end

function s = pf(ok)
if ok, s = 'OK'; else, s = 'FAIL'; end
end
