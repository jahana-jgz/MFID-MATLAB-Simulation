function s = mfid_scenario_fcn(t, SCN)
%#codegen
% Vehicle scenario: piecewise-constant driver/charger signals.
%   SCN rows: [t_start  ignition  plug_in  v2g_request]
%   s = [ignition; plug_in; v2g_request]  (0/1)
s = zeros(3, 1);
for k = 1:size(SCN, 1)
    if t >= SCN(k, 1)
        s(1) = SCN(k, 2); s(2) = SCN(k, 3); s(3) = SCN(k, 4);
    end
end
end
