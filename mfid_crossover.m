function [fc, pm] = mfid_crossover(f, L)
% Gain-crossover frequency fc (|L| = 1) and phase margin pm (deg) of loop gain L(f).
mag = abs(L); fc = NaN; pm = NaN;
i = find(mag(1:end-1) >= 1 & mag(2:end) < 1, 1);
if isempty(i), return; end
w = log(mag(i))/(log(mag(i)) - log(mag(i+1)));
fc = exp(log(f(i)) + w*(log(f(i+1)) - log(f(i))));
ph = mfid_unwrapdeg(L);
pm = 180 + ph(i) + w*(ph(i+1) - ph(i));
end
