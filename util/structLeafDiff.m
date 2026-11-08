function [D, nA, nB] = structLeafDiff(a, b, opts)
%STRUCTLEAFDIFF Leaf-by-leaf difference of two structs (MRSolve Step 3; the core of a future diffCars).
%
%   D = structLeafDiff(a, b)            cellstr, one line per difference, in a's leaf order then b's extras
%   [D, nA, nB] = structLeafDiff(a, b, opts)    nA / nB = number of leaves compared on each side
%     opts.ignore   cellstr of leaf paths (or path prefixes) to skip on BOTH sides, e.g. {'meta.source'}
%     opts.max      stop after this many differences (default inf)
%
% A leaf is any value that is not a scalar struct with fields; a row struct array is opened by index
% ('mass.components(3).mass_kg') and its size is compared as the pseudo-leaf 'path#size'. Two leaves are
% equal when their classes match and isequal is true (so NaN ~= NaN, and 0 == -0, as isequal has it).
% Messages: 'only in a: P', 'only in b: P', 'class P: a double, b logical', 'value P: a <v>, b <v>'.
if nargin < 3 || isempty(opts), opts = struct(); end
ign = getfield_or(opts, 'ignore', {}); mx = getfield_or(opts, 'max', inf);
A = leaves(a, '', ign); B = leaves(b, '', ign);
nA = size(A, 1); nB = size(B, 1);
kb = containers.Map(B(:, 1), num2cell(1:nB));
D = {}; usedB = false(1, nB);
for i = 1:nA
    if numel(D) >= mx, return, end
    p = A{i, 1};
    if ~isKey(kb, p), D{end + 1} = ['only in a: ' p]; continue, end %#ok<AGROW>
    j = kb(p); usedB(j) = true; va = A{i, 2}; vb = B{j, 2};
    if ~strcmp(class(va), class(vb))
        D{end + 1} = sprintf('class %s: a %s, b %s', p, class(va), class(vb)); %#ok<AGROW>
    elseif ~isequal(size(va), size(vb)) || ~isequal(va, vb)
        D{end + 1} = sprintf('value %s: a %s, b %s', p, show(va), show(vb)); %#ok<AGROW>
    end
end
for j = find(~usedB)
    if numel(D) >= mx, return, end
    D{end + 1} = ['only in b: ' B{j, 1}]; %#ok<AGROW>
end
end

function L = leaves(v, p, ign)
if ~isempty(p) && any(strcmp(p, ign) | startsWith(p, strcat(ign, '.')) | startsWith(p, strcat(ign, '(')))
    L = cell(0, 2); return
end
if isstruct(v) && isscalar(v) && ~isempty(fieldnames(v))
    L = cell(0, 2); f = fieldnames(v);
    for k = 1:numel(f), L = [L; leaves(v.(f{k}), dot(p, f{k}), ign)]; end %#ok<AGROW>
elseif isstruct(v) && numel(v) > 1 && isrow(v) && ~isempty(fieldnames(v))
    L = {[p '#size'], size(v)};
    for k = 1:numel(v), L = [L; leaves(v(k), sprintf('%s(%d)', p, k), ign)]; end %#ok<AGROW>
else
    L = {p, v};
end
end

function s = dot(p, f)
if isempty(p), s = f; else, s = [p '.' f]; end
end

function s = show(v)
if ischar(v) && size(v, 1) <= 1, s = ['''' v ''''];
elseif (isnumeric(v) || islogical(v)) && numel(v) <= 6, s = mat2str(v, 17);
else, s = sprintf('<%s %s>', class(v), mat2str(size(v)));
end
end
