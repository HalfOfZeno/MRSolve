function v = getNested(s, path, default)
%GETNESTED Read a dotted path from a nested struct, e.g. getNested(car, 'mass.cgHeight_m').
%   v = getNested(s, path)            errors if the path does not exist
%   v = getNested(s, path, default)   returns default instead of erroring
% A path element may carry a linear or 2-D index into a numeric field:
%   getNested(car, 'geometry.hpFront.tie.inner0(3)')   -> the z coordinate
%   getNested(car, 'setup.springCatalog_lbin(2)')
parts = strsplit(path, '.');
v = s;
for k = 1:numel(parts)
    [name, idx] = splitIndex(parts{k});
    if isstruct(v) && isfield(v, name)
        v = v.(name);
        if ~isempty(idx)
            try
                v = v(idx{:});
            catch
                if nargin >= 3, v = default; return, end
                error('getNested:badIndex', 'Path ''%s'': index %s is out of range.', path, parts{k});
            end
        end
    elseif nargin >= 3
        v = default; return
    else
        error('getNested:noField', 'Path ''%s'' does not exist (missing ''%s'').', path, name);
    end
end
end

function [name, idx] = splitIndex(part)
% 'inner0(3)' -> 'inner0', {3};  'M(2,1)' -> 'M', {2, 1};  'x' -> 'x', {}
idx = {};
t = regexp(part, '^([A-Za-z_]\w*)\(([^)]*)\)$', 'tokens', 'once');
if isempty(t), name = part; return, end
name = t{1};
nums = str2double(strsplit(t{2}, ','));
if any(isnan(nums)), error('getNested:badIndex', 'Bad index in ''%s''.', part); end
idx = num2cell(nums);
end
