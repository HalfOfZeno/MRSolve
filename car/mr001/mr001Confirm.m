function [car, L] = mr001Confirm(path, value, source, note, status)
%MR001CONFIRM Confirm (or propose) one MR001 input parameter.
%
%   mr001Confirm(path, value, source [, note])        -> status 'confirmed'
%   mr001Confirm(path, value, source, note, 'candidate')   a researched /
%                 vendor value pending the team's confirmation
%   mr001Confirm(path, [], source, note, 'confirmed')  confirm the value
%                 already in the car (no change)
%   [car, L] = mr001Confirm(...)   the rebuilt MR001 car and the ledger
%
%   path   : a ledger path (mr001Status lists them), e.g.
%            'geometry.wheelbase_m', 'powertrain.driveline.gear_ratios(3)',
%            'mass.components(2).mass_kg', 'tires.identity'
%   value  : numeric scalar / vector, or char for identity rows
%   source : where the number comes from - 'CAD 2026-10-25', 'service
%            manual p.1-3', 'weighed', 'Ohlins datasheet', 'team decision'
%
% The ledger (reports/MR001/ledger.json) is the record; carMR001() applies
% every confirmed / candidate value on top of the seed, so a confirmed
% number is in every later run without editing code. A value outside the
% registry's lo..hi band is accepted with a warning (the band is the
% sweep range, not a rule), a rule-bound violation is left to checkRules.

if nargin < 4, note = ''; end
if nargin < 5 || isempty(status), status = 'confirmed'; end
if ~any(strcmp(status, {'confirmed', 'candidate', 'unconfirmed', 'output'}))
    error('mr001Confirm:status', 'status must be confirmed | candidate | unconfirmed | output');
end
L = mr001Ledger('load');
k = find(strcmp(L.path, path), 1);
if isempty(k)
    error('mr001Confirm:path', 'No ledger row for ''%s''. mr001Status(''list'') prints the paths.', path);
end
car0 = carMR001(struct('applyLedger', false));
if isempty(value)
    try, value = getNested(carMR001(), path); catch, value = []; end
end
% range sanity from the registry
R = carRegistry();
r = find(R.path == string(path), 1);
if ~isempty(r) && isnumeric(value) && isscalar(value) && (value < R.lo(r) || value > R.hi(r))
    warning('mr001Confirm:range', '%s = %g is outside the registry band [%g %g] (%s).', path, value, R.lo(r), R.hi(r), R.units(r));
end
if ischar(value) || isstring(value), vTxt = jsonencode(char(value)); else, vTxt = jsonencode(value); end
L.value{k}  = vTxt;
L.status{k} = status;
L.source{k} = char(source);
if ~isempty(note), L.note{k} = char(note); end
L.date{k}   = datestr(now, 'yyyy-mm-dd');
mr001Ledger('save', L);
car = carMR001();
try
    old = getNested(car0, path);
    if isnumeric(old) && isnumeric(value), oldTxt = mat2str(old, 5); else, oldTxt = char(string(old)); end
catch
    oldTxt = '(none)';
end
fprintf('MR001 %-11s %-45s %s  (was %s)  [%s]\n', upper(status), path, strtrim(evalc('disp(value)')), oldTxt, char(source));
end
