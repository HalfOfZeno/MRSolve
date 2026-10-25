function out = mr001Status(mode, group)
%MR001STATUS Where the MR001 confirmation walk stands.
%
%   mr001Status                 progress per group + the next open items
%   mr001Status('next')         the next 12 unconfirmed inputs, in walk order
%   mr001Status('list')         every row, in walk order
%   mr001Status('list', 'Mass') one group
%   mr001Status('xlsx')         write reports/MR001/MR001_confirmation.xlsx
%   out = mr001Status(...)      the ledger table (filtered as printed)
%
% Walk order = the order the inputs feed each other: identity (what parts
% is this car built from) -> geometry inputs -> masses -> powertrain ->
% tyres -> chassis envelope -> steering -> brakes -> structure -> setup /
% design targets -> aero -> driver. Outputs (hardpoints, aero targets,
% rates, final drive, ...) are listed but never "confirmed": the suite
% designs them once the inputs above them are in.

if nargin < 1 || isempty(mode), mode = 'summary'; end
L = mr001Ledger('load');
car = carMR001();
cur = cell(height(L), 1);
for k = 1:height(L)
    try
        v = getNested(car, L.path{k});
        if ischar(v) || isstring(v), cur{k} = char(string(v));
        elseif isstruct(v), cur{k} = '(struct)';
        elseif isnumeric(v) || islogical(v), cur{k} = mat2str(double(v), 5);
        else, cur{k} = '?'; end
    catch
        t = regexp(L.path{k}, '^mass\.components\((\d+)\)\.(\w+)$', 'tokens', 'once');
        if ~isempty(t), cur{k} = mat2str(car.mass.components(str2double(t{1})).(t{2}), 5); else, cur{k} = '(missing)'; end
    end
end
L.current = cur;
isInput = ~strcmp(L.status, 'output');
switch lower(mode)
    case 'summary'
        fprintf('\nMR001 confirmation ledger  (%s)\n', mr001Ledger('file'));
        G = unique(L.group, 'stable');
        fprintf('%-12s %6s %10s %10s %8s\n', 'group', 'inputs', 'confirmed', 'candidate', 'outputs');
        for g = 1:numel(G)
            m = strcmp(L.group, G{g});
            fprintf('%-12s %6d %10d %10d %8d\n', G{g}, nnz(m & isInput), nnz(m & strcmp(L.status, 'confirmed')), ...
                nnz(m & strcmp(L.status, 'candidate')), nnz(m & ~isInput));
        end
        nI = nnz(isInput); nC = nnz(strcmp(L.status, 'confirmed'));
        fprintf('%-12s %6d %10d  -> %.0f %% of the inputs confirmed\n\n', 'TOTAL', nI, nC, 100 * nC / max(nI, 1));
        printRows(L(isInput & ~strcmp(L.status, 'confirmed'), :), 12, 'Next inputs to confirm (walk order):');
        out = L;
    case 'next'
        out = L(isInput & ~strcmp(L.status, 'confirmed'), :);
        printRows(out, 12, 'Next inputs to confirm (walk order):');
    case 'list'
        out = L;
        if nargin >= 2 && ~isempty(group), out = L(strcmpi(L.group, group), :); end
        printRows(out, height(out), 'MR001 ledger:');
    case 'xlsx'
        f = fullfile(fileparts(mr001Ledger('file')), 'MR001_confirmation.xlsx');
        T = L(:, {'order', 'group', 'path', 'label', 'units', 'current', 'status', 'source', 'date', 'note'});
        writetable(T, f, 'Sheet', 'Ledger');
        S = groupsummary(L, 'group', @(s) nnz(strcmp(s, 'confirmed')), 'status');
        writetable(S, f, 'Sheet', 'Progress');
        fprintf('Wrote %s\n', f);
        out = L;
    otherwise
        error('mr001Status:mode', 'mode must be summary | next | list | xlsx');
end
if nargout == 0, clear out; end
end

function printRows(T, nMax, title)
fprintf('%s\n', title);
fprintf('  %4s %-11s %-46s %-24s %-12s %s\n', '#', 'status', 'path', 'current', 'units', 'label');
for k = 1:min(height(T), nMax)
    c = T.current{k}; if numel(c) > 24, c = [c(1:21) '...']; end
    fprintf('  %4d %-11s %-46s %-24s %-12s %s\n', T.order(k), T.status{k}, T.path{k}, c, T.units{k}, T.label{k});
end
if height(T) > nMax, fprintf('  ... %d more (mr001Status(''list''))\n', height(T) - nMax); end
end
