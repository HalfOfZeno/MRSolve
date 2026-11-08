function car = buildCar(spec)
%BUILDCAR The one way to make a car in MRSolve: build it from a flat car spec (refactor Step 3, 8 Nov 2026).
%
%   car = buildCar('MR002F')     build the named spec (car/specs/<name>.m)
%   car = buildCar(spec)         build a spec struct (e.g. a branch made in memory, a test spec)
%
% WHAT IT DOES (and nothing else)
%   1. validates the spec (header, entry table, paths, non-empty source tags, reserved fields);
%   2. reads the spec's declared data files through ONE loader (loadDataFile below) that checks each file's
%      sha256 (text with CRLF normalised to LF) against spec.dataFiles - the only file reads buildCar makes;
%   3. assigns every leaf of the car ONCE, in spec order. A second write to the same field, a write inside a
%      field that was already assigned whole, or a write over a field that already has sub-fields, is an
%      error (buildCar:doubleWrite) that names the field and BOTH sources;
%   4. records provenance: car.meta.source = N x 2 cell {leaf path, source tag} (every leaf of the car, in
%      assignment order), car.meta.spec = {id, parent, reason, status, format}, car.meta.specHash = sha256 of
%      the canonical spec text (every entry, exact values in hex, the data-file hashes, the solve-constraints
%      block). No getenv, no persistent state, no other files, no defaults: a field the spec does not list is
%      not on the car.
%
% SPEC VALUES. A value is assigned as is, except
%   '<data:NAME>'       the struct read from data file NAME (flattened to its leaves, each tagged with the
%                       entry's source + the file and its hash);
%   '<repo>/a/b.ext'    fullfile(<repo root>, 'a', 'b.ext') - the repo root is the folder above car/;
%   a scalar struct     flattened to its leaves (so its leaves are single-assignment checked too).
% Text values may not start with '<' otherwise (reserved). Cell arrays, struct arrays, matrices and empty
% values are leaves.
%
% ERRORS buildCar:spec (malformed spec), buildCar:unknownSpec, buildCar:reserved, buildCar:doubleWrite,
% buildCar:dataFile (missing / unreadable / malformed data file), buildCar:dataHash (sha256 mismatch).
%
% See car/specs/MR002F.m for the format; tests/car/test_buildCar_MR002F.m for the equivalence with the old chain.

if ischar(spec) || isstring(spec)
    name = char(spec);
    if isempty(regexp(name, '^MR\d{3}[A-Z](_[a-z]+)?$', 'once'))
        error('buildCar:unknownSpec', 'buildCar: "%s" is not a car spec name (MR + 3 digits + revision letter, e.g. MR002F).', name);
    end
    w = which(name);    % (not exist: reports/MR002F is a folder of the same name on the path)
    if isempty(w) || ~endsWith(w, [name '.m'])
        error('buildCar:unknownSpec', 'buildCar: no spec file car/specs/%s.m on the path.', name);
    end
    spec = feval(name);
end
validateSpec(spec);
root = fileparts(fileparts(mfilename('fullpath')));
data = struct();
for k = 1:numel(spec.dataFiles)
    data.(spec.dataFiles(k).name) = loadDataFile(spec.dataFiles(k), root);
end

reserved = {'meta.source', 'meta.spec', 'meta.specHash'};
src = containers.Map('KeyType', 'char', 'ValueType', 'char');   % leaf path -> source tag
inner = containers.Map('KeyType', 'char', 'ValueType', 'char'); % proper prefix of a written leaf -> that leaf
order = cell(0, 2);
car = struct();
for i = 1:size(spec.entries, 1)
    p = spec.entries{i, 1}; v = spec.entries{i, 2}; s = spec.entries{i, 3};
    [v, s] = resolveValue(v, s, p, data, root);
    L = flattenValue(p, v);
    for j = 1:size(L, 1)
        lp = L{j, 1};
        if any(strcmp(lp, reserved)) || any(startsWith(lp, strcat(reserved, '.')))
            error('buildCar:reserved', 'buildCar: entry %d (%s) writes %s, which buildCar reserves for itself.', i, p, lp);
        end
        claim(lp, s, src, inner);
        car = subsasgn(car, pathSubs(lp), L{j, 2});
        order(end + 1, :) = {lp, s}; %#ok<AGROW>
    end
end
car.meta.spec = struct('id', spec.id, 'parent', spec.parent, 'reason', spec.reason, 'status', spec.status, ...
                       'format', getfield_or(spec, 'format', 'MRSolve car spec v1'));
car.meta.source = order;
car.meta.specHash = specHash(spec, data);
end

% ======================================================================================================== spec checks
function validateSpec(spec)
if ~isstruct(spec) || ~isscalar(spec), error('buildCar:spec', 'buildCar: the spec must be a scalar struct.'); end
need = {'id', 'parent', 'reason', 'status', 'entries', 'dataFiles'};
miss = need(~isfield(spec, need));
if ~isempty(miss), error('buildCar:spec', 'buildCar: the spec lacks %s.', strjoin(miss, ', ')); end
for f = {'id', 'parent', 'reason', 'status'}
    if ~ischar(spec.(f{1})), error('buildCar:spec', 'buildCar: spec.%s must be text.', f{1}); end
end
if isempty(spec.id), error('buildCar:spec', 'buildCar: spec.id is empty.'); end
if ~any(strcmp(spec.status, {'main', 'branch', 'frozen'}))
    error('buildCar:spec', 'buildCar: spec.status "%s" is not main | branch | frozen.', spec.status);
end
E = spec.entries;
if ~iscell(E) || (~isempty(E) && size(E, 2) ~= 3), error('buildCar:spec', 'buildCar: spec.entries must be an N x 3 cell {path, value, source}.'); end
for i = 1:size(E, 1)
    if ~ischar(E{i, 1}) || isempty(regexp(E{i, 1}, '^[A-Za-z]\w*(\(\d+\))?(\.[A-Za-z]\w*(\(\d+\))?)*$', 'once'))
        error('buildCar:spec', 'buildCar: entry %d: bad path %s.', i, disp1(E{i, 1}));
    end
    if ~ischar(E{i, 3}) || isempty(strtrim(E{i, 3}))
        error('buildCar:spec', 'buildCar: entry %d (%s) has no source tag.', i, E{i, 1});
    end
end
D = spec.dataFiles;
if ~isempty(D)
    if ~isstruct(D) || ~all(isfield(D, {'name', 'path', 'sha256'}))
        error('buildCar:spec', 'buildCar: spec.dataFiles must be a struct array with name, path, sha256.');
    end
    if numel(unique({D.name})) ~= numel(D), error('buildCar:spec', 'buildCar: duplicate data file names.'); end
    for k = 1:numel(D)
        if ~isvarname(D(k).name), error('buildCar:spec', 'buildCar: data file name "%s" is not an identifier.', D(k).name); end
        if isempty(regexp(D(k).sha256, '^[0-9a-f]{64}$', 'once'))
            error('buildCar:spec', 'buildCar: data file %s: sha256 must be 64 lower-case hex characters.', D(k).name);
        end
    end
end
end

function s = disp1(x)
if ischar(x), s = ['"' x '"']; else, s = ['<' class(x) '>']; end
end

% ==================================================================================================== value handling
function [v, s] = resolveValue(v, s, p, data, root)
if ~ischar(v) || isempty(v) || v(1) ~= '<', return, end
t = regexp(v, '^<data:([A-Za-z]\w*)>$', 'tokens', 'once');
if ~isempty(t)
    if ~isfield(data, t{1})
        error('buildCar:spec', 'buildCar: %s refers to data file "%s", which spec.dataFiles does not declare.', p, t{1});
    end
    D = data.(t{1});
    if ~isempty(D.target) && ~strcmp(D.target, p)
        error('buildCar:spec', 'buildCar: data file %s is declared for %s but entry %s uses it.', t{1}, D.target, p);
    end
    v = D.value; s = sprintf('%s [%s sha256 %s]', s, D.path, D.sha256(1:12));
    return
end
if startsWith(v, '<repo>/')
    parts = strsplit(v(numel('<repo>/') + 1:end), '/');
    v = fullfile(root, parts{:});
    return
end
error('buildCar:reserved', 'buildCar: %s: text values starting with "<" are reserved ("%s").', p, v);
end

function L = flattenValue(p, v)
% leaves of a value: a scalar struct with fields is opened, a row struct array is opened by index, the rest is a leaf
if isstruct(v) && isscalar(v) && ~isempty(fieldnames(v))
    L = cell(0, 2);
    f = fieldnames(v);
    for k = 1:numel(f), L = [L; flattenValue([p '.' f{k}], v.(f{k}))]; end %#ok<AGROW>
elseif isstruct(v) && numel(v) > 1 && isrow(v) && ~isempty(fieldnames(v))
    L = cell(0, 2);
    for k = 1:numel(v), L = [L; flattenValue(sprintf('%s(%d)', p, k), v(k))]; end %#ok<AGROW>
else
    L = {p, v};
end
end

function claim(lp, s, src, inner)
% single assignment: lp must not be written, must not lie inside a written leaf, must not contain written leaves
if isKey(src, lp)
    error('buildCar:doubleWrite', 'buildCar: %s is assigned twice: first by "%s", again by "%s".', lp, src(lp), s);
end
if isKey(inner, lp)
    q = inner(lp);
    error('buildCar:doubleWrite', 'buildCar: %s would overwrite %s (assigned by "%s"); second writer "%s".', lp, q, src(q), s);
end
pre = prefixes(lp);
for k = 1:numel(pre)
    if isKey(src, pre{k})
        error('buildCar:doubleWrite', 'buildCar: %s writes inside %s, which "%s" already assigned whole; second writer "%s".', ...
            lp, pre{k}, src(pre{k}), s);
    end
end
src(lp) = s; %#ok<NASGU> containers.Map is a handle
for k = 1:numel(pre)
    if ~isKey(inner, pre{k}), inner(pre{k}) = lp; end %#ok<NASGU>
end
end

function pre = prefixes(p)
% proper prefixes at every '.' and '(' boundary: 'a.b(2).c' -> {'a', 'a.b', 'a.b(2)'}
cut = regexp(p, '[.(]');
pre = cell(1, numel(cut));
for k = 1:numel(cut), pre{k} = p(1:cut(k) - 1); end
end

function S = pathSubs(p)
% 'a.b(3).c' -> subsasgn structure. Each dotted part is parsed on its own: MATLAB's regexp drops a token nested in
% an optional non-capturing group, so the index must be matched by a pattern in which it is not optional.
parts = strsplit(p, '.');
S = struct('type', {}, 'subs', {});
for k = 1:numel(parts)
    m = regexp(parts{k}, '^([A-Za-z]\w*)\((\d+)\)$', 'tokens', 'once');
    if isempty(m)
        S(end + 1) = struct('type', '.', 'subs', parts{k}); %#ok<AGROW>
    else
        S(end + 1) = struct('type', '.', 'subs', m{1}); %#ok<AGROW>
        S(end + 1) = struct('type', '()', 'subs', {{str2double(m{2})}}); %#ok<AGROW>
    end
end
end

% ========================================================================================================= data files
function D = loadDataFile(df, root)
%LOADDATAFILE The single reader of car data files: sha256 check, then parse. Format (data/car/<id>/*.csv):
% '#' comment lines, a header 'path,class,rows,cols,value,hex', one row per leaf. double / logical values are
% taken from the hex column (IEEE-754 binary64, num2hex form, column-major), and the decimal column must agree
% with it to within 2 ulp (guards against a hand edit of one column only); char values are the value column.
p = df.path;
if isempty(regexp(p, '^([A-Za-z]:[\\/]|[\\/])', 'once')), p = fullfile(root, strrep(p, '/', filesep)); end
if ~isfile(p), error('buildCar:dataFile', 'buildCar: data file %s (%s) not found.', df.name, p); end
txt = fileread(p);
txt = strrep(txt, sprintf('\r\n'), sprintf('\n'));
if any(txt > 127), error('buildCar:dataFile', 'buildCar: data file %s is not ASCII.', p); end
h = sha256hex(txt);
if ~strcmp(h, df.sha256)
    error('buildCar:dataHash', 'buildCar: data file %s (%s) has sha256 %s, the spec declares %s - the file changed; a new value is a new spec commit.', ...
        df.name, df.path, h, df.sha256);
end
lines = strsplit(txt, sprintf('\n'));
lines = lines(~cellfun(@isempty, lines) & ~startsWith(lines, '#'));
if isempty(lines) || ~strcmp(lines{1}, 'path,class,rows,cols,value,hex')
    error('buildCar:dataFile', 'buildCar: data file %s: missing header line path,class,rows,cols,value,hex.', p);
end
v = struct(); seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
for k = 2:numel(lines)
    f = strsplit(lines{k}, ',', 'CollapseDelimiters', false);
    if numel(f) ~= 6, error('buildCar:dataFile', 'buildCar: %s line "%s": expected 6 comma-separated fields.', p, lines{k}); end
    if isKey(seen, f{1}), error('buildCar:doubleWrite', 'buildCar: data file %s lists %s twice.', p, f{1}); end
    seen(f{1}) = k;
    r = str2double(f{3}); c = str2double(f{4});
    switch f{2}
        case 'char'
            if r == 0 && c == 0, x = ''; elseif r == 1 && numel(f{5}) == c, x = f{5};
            else, error('buildCar:dataFile', 'buildCar: %s %s: char size %dx%d does not match "%s".', p, f{1}, r, c, f{5}); end
        case {'double', 'logical'}
            hx = strsplit(strtrim(f{6}), ' '); dc = strsplit(strtrim(f{5}), ' ');
            if r * c == 0, hx = {}; dc = {}; end
            if numel(hx) ~= r * c || numel(dc) ~= r * c
                error('buildCar:dataFile', 'buildCar: %s %s: %d hex / %d decimal values for a %dx%d array.', p, f{1}, numel(hx), numel(dc), r, c);
            end
            if r * c == 0
                x = zeros(r, c); d = x;
            else
                x = reshape(hex2num(char(hx(:))), r, c);
                d = reshape(str2double(dc), r, c);
            end
            if any(abs(d(:) - x(:)) > 2 * eps(x(:)))
                error('buildCar:dataFile', 'buildCar: %s %s: the decimal and hex columns disagree.', p, f{1});
            end
            if strcmp(f{2}, 'logical'), x = logical(x); end
        otherwise
            error('buildCar:dataFile', 'buildCar: %s %s: class "%s" is not char | double | logical.', p, f{1}, f{2});
    end
    v = subsasgn(v, pathSubs(f{1}), x);
end
D = struct('value', v, 'path', df.path, 'sha256', h, 'target', getfield_or(df, 'target', ''));
end

function h = sha256hex(txt)
if exist('OCTAVE_VERSION', 'builtin'), h = hash('sha256', txt); return, end   % GNU Octave (offline checks only)
if ~usejava('jvm'), error('buildCar:dataFile', 'buildCar: sha256 needs the Java VM (MATLAB started with -nojvm).'); end
md = java.security.MessageDigest.getInstance('SHA-256');
md.update(uint8(txt));
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'), 2).', 1, []));
end

% ========================================================================================================= spec hash
function h = specHash(spec, data)
% sha256 of a canonical text of the spec: header, every entry (path, exact value, source), data-file hashes,
% the solve-constraints block. Independent of field order in structs (fields sorted) and of the machine.
parts = {['id=' spec.id], ['parent=' spec.parent], ['reason=' spec.reason], ['status=' spec.status]};
for k = 1:numel(spec.dataFiles)
    parts{end + 1} = sprintf('data %s %s %s', spec.dataFiles(k).name, spec.dataFiles(k).path, data.(spec.dataFiles(k).name).sha256); %#ok<AGROW>
end
for i = 1:size(spec.entries, 1)
    parts{end + 1} = sprintf('%s\t%s\t%s', spec.entries{i, 1}, canon(spec.entries{i, 2}), spec.entries{i, 3}); %#ok<AGROW>
end
if isfield(spec, 'solveConstraints'), parts{end + 1} = ['solveConstraints ' canon(spec.solveConstraints)]; end
h = sha256hex(strjoin(parts, sprintf('\n')));
end

function t = canon(v)
sz = sprintf('%dx', size(v)); sz = sz(1:end - 1);
if ischar(v)
    t = ['c' sz ':' double2txt(double(v))];
elseif islogical(v)
    t = ['l' sz ':' char('0' + v(:)')];
elseif isa(v, 'double') || isa(v, 'single')
    cl = class(v);
    if isempty(v), t = [cl(1) sz ':']; else, x = num2hex(v(:)); t = [cl(1) sz ':' reshape(x.', 1, [])]; end
elseif isinteger(v)
    t = [class(v) sz ':' sprintf('%d,', v(:))];
elseif iscell(v)
    c = cellfun(@canon, v(:)', 'UniformOutput', false);
    t = ['{' sz ':' strjoin(c, ',') '}'];
elseif isstruct(v)
    f = sort(fieldnames(v))';
    c = cell(1, numel(v));
    for k = 1:numel(v)
        c{k} = strjoin(cellfun(@(n) [n '=' canon(v(k).(n))], f, 'UniformOutput', false), ';');
    end
    t = ['s' sz ':(' strjoin(c, ')(') ')'];
else
    error('buildCar:spec', 'buildCar: spec value of class %s cannot be hashed.', class(v));
end
end

function t = double2txt(d)
% text characters as their codes (keeps the canonical text one line and ASCII whatever the value holds)
t = sprintf('%x.', d);
end
