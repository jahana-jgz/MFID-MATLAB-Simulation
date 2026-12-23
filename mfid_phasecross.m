function [fg, gm] = mfid_phasecross(f, L)
% Phase-crossover frequency fg (phase = -180 deg) and gain margin gm (dB) of loop gain L(f).
ph = mfid_unwrapdeg(L); fg = NaN; gm = Inf;
i = find(ph(1:end-1) > -180 & ph(2:end) <= -180, 1);
if isempty(i), return; end
w = (ph(i) + 180)/(ph(i) - ph(i+1));
fg = exp(log(f(i)) + w*(log(f(i+1)) - log(f(i))));
mag = abs(L(i)) + w*(abs(L(i+1)) - abs(L(i)));
gm = -20*log10(mag);
end
