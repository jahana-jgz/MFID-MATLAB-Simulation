function mfid_init_ws(MODE)
% MFID_INIT_WS  Puts all model variables in the base workspace.
%   mfid_init_ws(1)  G2V,  mfid_init_ws(2)  V2G,  mfid_init_ws(3)  LDC
%   mfid_init_ws('auto')  variables for mfid_auto.slx
% Called automatically by the models (InitFcn) when the variables are missing,
% e.g. after "clear" or when the Run button is pressed directly.
if nargin < 1, MODE = 1; end
if ischar(MODE) && strcmpi(MODE, 'auto')
    S = mfid_auto_setup(100e-9);
else
    S = mfid_sim_setup(MODE);
end
f = fieldnames(S);
for q = 1:numel(f), assignin('base', f{q}, S.(f{q})); end
if isfield(S, 'mode_name')
    fprintf('MFID workspace variables loaded (%s mode).\n', S.mode_name);
else
    fprintf('MFID workspace variables loaded (automatic-mode model).\n');
end
end
