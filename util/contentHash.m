function h = contentHash(x)
%CONTENTHASH Content hash of any MATLAB value made of structs, cells, tables, numbers, text, logicals and function
% handles: util/structHash.m applied to a JSON-safe copy of x.
%
%   h = contentHash(x)      16-character lower-case hex string (MD5 of the JSON text, first 64 bits)
%
% CONTRACT
%   Same content -> same hash, in any session, on any machine, whatever the file it was loaded from (no paths, dates or
%   handles enter). Different content -> different hash, with these documented blind spots:
%     - numbers are compared at jsonencode's printed precision (15-17 significant digits, see structHash);
%     - row and column vectors of the same values hash the same (JSON has no orientation);
%     - text characters above char 255 are folded by structHash's uint8 cast;
%     - a function handle hashes by its text (func2str), not by the workspace an anonymous function captured.
%   Non-finite doubles (NaN, Inf, -Inf), which jsonencode would all write as null, are kept distinct.
%   A value of a class not listed below is an ERROR (never silently skipped): extend jsonSafe for it.
%
% Conversions (jsonSafe): table -> scalar struct of its columns (+ VariableNames); function_handle -> func2str text;
% string -> char / cellstr; datetime -> ISO text; duration -> seconds; categorical -> cellstr; containers.Map -> keys and
% values; griddedInterpolant -> grid, values and methods; sparse -> full; numeric with non-finite entries -> struct with
% the finite data and the indices of NaN / +Inf / -Inf; complex -> error.
h = structHash(jsonSafe(x, 'x'));
end

function y = jsonSafe(x, where)
% recursive JSON-safe copy of x; 'where' is the field path, used in error messages only
if isstruct(x)
    fn = fieldnames(x);
    if isempty(x)
        y = struct('emptyStructFields', {fn'}, 'size', size(x)); return
    end
    y = x;
    for i = 1:numel(x)
        for k = 1:numel(fn)
            y(i).(fn{k}) = jsonSafe(x(i).(fn{k}), sprintf('%s(%d).%s', where, i, fn{k}));
        end
    end
elseif iscell(x)
    y = cell(size(x));
    for i = 1:numel(x), y{i} = jsonSafe(x{i}, sprintf('%s{%d}', where, i)); end
elseif istable(x)
    y = struct('tableVariableNames', {x.Properties.VariableNames}, 'height', height(x), ...
        'columns', jsonSafe(table2struct(x, 'ToScalar', true), [where '.columns']));
elseif isa(x, 'function_handle')
    y = struct('function_handle', func2str(x));
elseif ischar(x) || islogical(x)
    y = x;
elseif isstring(x)
    y = struct('string', {cellstr(x)}, 'size', size(x));
elseif isa(x, 'datetime')
    y = struct('datetime', {cellstr(char(x, 'yyyy-MM-dd''T''HH:mm:ss.SSSSSSSSS'))}, 'timeZone', x.TimeZone);
elseif isa(x, 'duration')
    y = struct('duration_s', jsonSafe(seconds(x), [where '.duration_s']));
elseif iscategorical(x)
    y = struct('categorical', {cellstr(x)}, 'size', size(x));
elseif isa(x, 'containers.Map')
    k = keys(x); v = values(x);
    y = struct('mapKeys', {jsonSafe(k, [where '.keys'])}, 'mapValues', {jsonSafe(v, [where '.values'])});
elseif isa(x, 'griddedInterpolant')
    y = struct('griddedInterpolant', true, 'GridVectors', {jsonSafe(x.GridVectors, [where '.GridVectors'])}, ...
        'Values', jsonSafe(x.Values, [where '.Values']), 'Method', x.Method, 'ExtrapolationMethod', x.ExtrapolationMethod);
elseif isnumeric(x)
    if ~isreal(x)
        error('contentHash:complex', 'contentHash: complex value at %s is not supported.', where);
    end
    if issparse(x), x = full(x); end
    if isfloat(x) && ~all(isfinite(x(:)))
        d = x; bad = ~isfinite(d); d(bad) = 0;
        y = struct('finiteData', d, 'size', size(x), 'nanIdx', find(isnan(x(:)))', ...
            'posInfIdx', find(x(:) == Inf)', 'negInfIdx', find(x(:) == -Inf)');
    else
        y = x;
    end
else
    error('contentHash:class', 'contentHash: value of class "%s" at %s is not supported - extend jsonSafe in util/contentHash.m.', class(x), where);
end
end
