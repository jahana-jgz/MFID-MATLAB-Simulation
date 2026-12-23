function p = mfid_unwrapdeg(H)
% Unwrapped phase of a complex frequency response, in degrees.
p = unwrap(angle(H))*180/pi;
end
