function s = setNested(s, path, value)
%SETNESTED Write a dotted path into a nested struct, creating levels as needed.
%   car = setNested(car, 'setup.springRateFront_Npmm', 30);
%   car = setNested(car, 'geometry.hpFront.tie.inner0(3)', 340);   % one element of a vector field
parts = strsplit(path, '.');
s = setRec(s, parts, value);
end
function s = setRec(s, parts, value)
[name, idx] = splitIndex(parts{1});
if numel(parts) == 1
    if isempty(idx)
        s.(name) = value;
    else
        if ~isfield(s, name), s.(name) = []; end
        tmp = s.(name); tmp(idx{:}) = value; s.(name) = tmp;
    end
else
    if ~isempty(idx), error('setNested:index', 'An index is only allowed on the last path element (''%s'').', parts{1}); end
    if ~isfield(s, name) || ~isstruct(s.(name))
        s.(name) = struct();
    end
    s.(name) = setRec(s.(name), parts(2:end), value);
end
end
function [name, idx] = splitIndex(part)
idx = {};
t = regexp(part, '^([A-Za-z_]\w*)\(([^)]*)\)$', 'tokens', 'once');
if isempty(t), name = part; return, end
name = t{1};
nums = str2double(strsplit(t{2}, ','));
if any(isnan(nums)), error('setNested:badIndex', 'Bad index in ''%s''.', part); end
idx = num2cell(nums);
end
