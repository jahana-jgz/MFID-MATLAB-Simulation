function Lg = mfid_getlog(out, name)
% MFID_GETLOG  Returns a logged To Workspace signal as an N x M matrix
% (column 1 = time). Works for every way Simulink can save it:
% 3-D array (M x 1 x N), 2-D array, timeseries or structure with time.
if nargin < 2, name = 'mfid_log'; end
Lg = [];
if isa(out, 'Simulink.SimulationOutput')
    try, Lg = out.get(name); catch, end
end
if isempty(Lg)       % saved to the base workspace instead (single-output option off)
    try, Lg = evalin('base', name); catch, end
end
if isempty(Lg)
    error(['"%s" is empty: the simulation logged no data. Check that the To Workspace block ' ...
           '"%s" is connected and look at Debug > Diagnostics in Simulink for errors.'], name, name);
end
if isa(Lg, 'timeseries')
    d = squeeze(Lg.Data);
    if size(d,1) ~= numel(Lg.Time), d = d.'; end
    Lg = [Lg.Time(:) d];
elseif isstruct(Lg) && isfield(Lg, 'signals')
    d = squeeze(Lg.signals.values);
    if size(d,1) ~= numel(Lg.time), d = d.'; end
    Lg = [Lg.time(:) d];
end
if ndims(Lg) == 3, Lg = reshape(Lg, size(Lg,1)*size(Lg,2), size(Lg,3)).'; end
if size(Lg,1) < size(Lg,2), Lg = Lg.'; end
Lg = double(Lg);
end
