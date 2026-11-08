function tests = test_buildCar_MR002F
%TEST_BUILDCAR_MR002F MRSolve Step 3: the flat MR002F spec (car/specs/MR002F.m) built by car/buildCar.m.
%   (a) buildCar('MR002F') equals the old chain's scored car field for field (the chain is rebuilt here exactly as
%       tests/baseline/makeBaseline.m builds it; every leaf compared with isequal + class; first 20 differences shown)
%   (b) single assignment: a second write to a field throws buildCar:doubleWrite naming both sources (toy specs);
%       the data-file loader checks sha256 and is exact (toy data file)
%   (c) provenance: every leaf of the built car has exactly one non-empty tag in car.meta.source
%   (d) no hidden inputs (static check of buildCar.m / MR002F.m); lineage header; spec hash
% The score (368.2661, bars [700 500]) is checked separately - Step 3 VERIFY.md.
% Run: runTestsInBackground({'test_buildCar_MR002F'}, 'step3_buildCar')   (the chain rebuild calls carDerive once)
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tc.TestData.spec = MR002F();
tc.TestData.car = buildCar('MR002F');
end

% ------------------------------------------------------------------------------------------------ (a) equality
function testEqualsChainCar(tc)
chain = chainCar(tc.TestData.root);
built = tc.TestData.car;
[D, nA, nB] = structLeafDiff(chain, built, struct('ignore', {{'meta.source', 'meta.spec', 'meta.specHash'}}));
n = min(20, numel(D));
fprintf('STEP3 equality: chain %d leaves, buildCar %d leaves, %d differences\n', nA, nB, numel(D));
for k = 1:n, fprintf('  %s\n', D{k}); end
tc.verifyEmpty(D, sprintf('buildCar(''MR002F'') differs from the chain car in %d leaves; first %d:\n%s', ...
    numel(D), n, strjoin(D(1:n), newline)));
b = built; b.meta = rmfield(b.meta, {'source', 'spec', 'specHash'});
tc.verifyTrue(isequal(chain, b), 'whole-struct isequal(chain car, buildCar car without its provenance fields)');
end

% ---------------------------------------------------------------------------------------- (b) single assignment
function testSingleAssignment(tc)
cases = {
    {'a.b', 1, 'writer one'; 'a.b', 2, 'writer two'},                           'a.b'      % same field twice
    {'a', 1, 'writer one'; 'a.b', 2, 'writer two'},                             'a.b'      % inside a written field
    {'a.b.c', 1, 'writer one'; 'a.b', 2, 'writer two'},                         'a.b'      % over a field with sub-fields
    {'a', struct('b', 1, 'c', 2), 'writer one'; 'a.c', 3, 'writer two'},        'a.c'      % struct value, then a leaf
    {'p(2).x', 1, 'writer one'; 'p(2).x', 5, 'writer two'},                     'p(2).x'   % indexed path
    {'p(2).x', 1, 'writer one'; 'p(2)', struct('x', 5), 'writer two'},          'p(2).x'   % indexed struct value
    };
for k = 1:size(cases, 1)
    spec = toySpec(cases{k, 1});
    tc.verifyError(@() buildCar(spec), 'buildCar:doubleWrite', sprintf('case %d', k));
    msg = errorMessage(@() buildCar(spec));
    tc.verifySubstring(msg, 'writer one', sprintf('case %d names the first writer', k));
    tc.verifySubstring(msg, 'writer two', sprintf('case %d names the second writer', k));
    tc.verifySubstring(msg, cases{k, 2}, sprintf('case %d names the field', k));
end
% a legal toy spec builds exactly what it lists, one tag per leaf, in order
spec = toySpec({'a.b', 1, 's1'; 'a.c', 'txt', 's2'; 'p(1).x', true, 's3'; 'p(2).x', false, 's4'; ...
                'q', struct('r', [1 2], 's', {{'u'}}), 's5'; 'e', [], 's6'; 'z', '', 's7'});
car = buildCar(spec);
tc.verifyEqual(car.a, struct('b', 1, 'c', 'txt'));
tc.verifyEqual(size(car.p), [1 2]); tc.verifyEqual([car.p.x], [true false]);
tc.verifyEqual(car.q.r, [1 2]); tc.verifyEqual(car.q.s, {'u'});
tc.verifyEqual(car.e, []); tc.verifyEqual(car.z, '');
tc.verifyEqual(car.meta.source, {'a.b', 's1'; 'a.c', 's2'; 'p(1).x', 's3'; 'p(2).x', 's4'; 'q.r', 's5'; 'q.s', 's5'; 'e', 's6'; 'z', 's7'});
tc.verifyEqual(car.meta.spec.id, 'MR999Z');
% reserved fields, reserved text, missing tags, bad paths
tc.verifyError(@() buildCar(toySpec({'meta.source', 1, 's'})), 'buildCar:reserved');
tc.verifyError(@() buildCar(toySpec({'meta.specHash', 'x', 's'})), 'buildCar:reserved');
tc.verifyError(@() buildCar(toySpec({'a', '<oops>', 's'})), 'buildCar:reserved');
tc.verifyError(@() buildCar(toySpec({'a', 1, ''})), 'buildCar:spec');
tc.verifyError(@() buildCar(toySpec({'a..b', 1, 's'})), 'buildCar:spec');
tc.verifyError(@() buildCar(toySpec({'a', '<data:nope>', 's'})), 'buildCar:spec');
tc.verifyError(@() buildCar('notASpec'), 'buildCar:unknownSpec');
end

function testDataFileLoader(tc)
d = tempname; mkdir(d); cleanup = onCleanup(@() rmdir(d, 's'));
f = fullfile(d, 'toy.csv');
x = 0.1 + 0.2;                      % 0.30000000000000004: only the hex column carries it exactly
lf = newline;
txt = ['# toy data file' lf 'path,class,rows,cols,value,hex' lf ...
       sprintf('k.x,double,1,2,%.17g 2,%s %s', x, num2hex(x), num2hex(2)) lf ...
       'k.s,char,1,3,abc,' lf 'k.e,double,0,0,,' lf sprintf('k.t,logical,1,1,1,%s', num2hex(1)) lf ...
       sprintf('m.n,double,2,1,%.17g %.17g,%s %s', pi, -0.5, num2hex(pi), num2hex(-0.5)) lf];
writeText(f, txt);
spec = toySpec({'w', '<data:toy>', 'toy source'});
spec.dataFiles = struct('name', 'toy', 'path', f, 'sha256', sha256(txt), 'target', 'w');
car = buildCar(spec);
tc.verifyEqual(num2hex(car.w.k.x(1)), num2hex(x), 'exact value from the hex column');
tc.verifyEqual(car.w.k.x, [x 2]); tc.verifyEqual(car.w.k.s, 'abc'); tc.verifyEqual(car.w.k.e, zeros(0, 0));
tc.verifyEqual(car.w.k.t, true); tc.verifyEqual(car.w.m.n, [pi; -0.5]);
tc.verifySubstring(car.meta.source{1, 2}, 'toy source');
tc.verifySubstring(car.meta.source{1, 2}, spec.dataFiles.sha256(1:12));
writeText(f, strrep(txt, lf, sprintf('\r\n')));             % a CRLF checkout hashes the same
car2 = buildCar(spec); tc.verifyEqual(car2.w, car.w);
writeText(f, strrep(txt, 'abc', 'abd'));                      % one changed byte is refused
tc.verifyError(@() buildCar(spec), 'buildCar:dataHash');
spec2 = spec; spec2.entries{1, 1} = 'v';                      % a data file used for another field than declared
writeText(f, txt);
tc.verifyError(@() buildCar(spec2), 'buildCar:spec');
end

% ------------------------------------------------------------------------------------------------ (c) provenance
function testProvenanceCoverage(tc)
car = tc.TestData.car; S = car.meta.source;
tc.verifyEqual(size(S, 2), 2, 'meta.source is N x 2 {path, tag}');
tc.verifyEqual(numel(unique(S(:, 1))), size(S, 1), 'a leaf is tagged more than once');
tc.verifyTrue(all(cellfun(@(t) ischar(t) && ~isempty(strtrim(t)), S(:, 2))), 'empty source tag');
c = car; c.meta = rmfield(c.meta, {'source', 'spec', 'specHash'});
L = leafPaths(c, '');
tc.verifyEmpty(setdiff(L, S(:, 1)), 'leaves of the car without a source tag');
tc.verifyEmpty(setdiff(S(:, 1), L), 'source tags for fields the car does not have');
hp = S(startsWith(S(:, 1), 'geometry.hpFront.'), 2);
tc.verifyNotEmpty(hp); tc.verifyTrue(all(contains(hp, 'r77')) && all(contains(hp, 'sha256')), 'hpFront leaves carry the r77 tag + file hash');
w = regexp(S(:, 2), '^[^ :(\[]+', 'match', 'once');
[u, ~, j] = unique(w); n = accumarray(j(:), 1);
fprintf('STEP3 provenance: %d leaves; by first word: %s\n', size(S, 1), strjoin(arrayfun(@(k) sprintf('%s %d', u{k}, n(k)), 1:numel(u), 'UniformOutput', false), ', '));
end

% --------------------------------------------------------------------------------- (d) header, hash, no hidden inputs
function testLineageAndHash(tc)
spec = tc.TestData.spec; car = tc.TestData.car;
tc.verifyEqual(spec.id, 'MR002F'); tc.verifyEqual(spec.parent, 'MR002E'); tc.verifyEqual(spec.status, 'main');
tc.verifyNotEmpty(spec.reason);
tc.verifyEqual(car.meta.spec.id, 'MR002F');
tc.verifyTrue(~isempty(regexp(car.meta.specHash, '^[0-9a-f]{64}$', 'once')), 'specHash is a sha256 hex string');
c1 = buildCar(spec); tc.verifyEqual(c1.meta.specHash, car.meta.specHash, 'same spec, same hash');
k = find(strcmp(spec.entries(:, 1), 'aero.CL'));
spec2 = spec; spec2.entries{k, 2} = spec.entries{k, 2} * (1 + eps);
c2 = buildCar(spec2); tc.verifyNotEqual(c2.meta.specHash, car.meta.specHash, 'a one-ulp change changes the hash');
spec3 = spec; spec3.entries{k, 3} = 'another source';
c3 = buildCar(spec3); tc.verifyNotEqual(c3.meta.specHash, car.meta.specHash, 'a source change changes the hash');
tc.verifyTrue(isfield(spec, 'solveConstraints'), 'the spec carries the solve-constraints block');
end

function testNoHiddenInputs(tc)
root = tc.TestData.root;
code = stripComments(fileread(fullfile(root, 'car', 'buildCar.m')));
hit = regexp(code, '\<(getenv|load|save|fopen|readtable|readmatrix|dir|cd|evalin|assignin|persistent|global|eval|input)\>', 'match');
tc.verifyEmpty(hit, sprintf('buildCar.m uses %s', strjoin(unique(hit), ', ')));
tc.verifyEqual(numel(regexp(code, '\<fileread\>')), 1, 'buildCar reads files in one place only (loadDataFile)');
code = stripComments(stripStrings(fileread(fullfile(root, 'car', 'specs', 'MR002F.m'))));
hit = regexp(code, '\<(getenv|load|save|fopen|fileread|readtable|readmatrix|dir|exist|isfile|evalin|assignin|persistent|global|eval|feval|input|rand|randn|datetime|now|clock)\>', 'match');
tc.verifyEmpty(hit, sprintf('MR002F.m uses %s', strjoin(unique(hit), ', ')));
end

% ======================================================================================================== helpers
function [car, spr, kw] = chainCar(root)
% the car of tests/baseline/makeBaseline.m lines 21-27 ('score' part), call for call, with the two environment
% variables the chain reads cleared for the build (MR001_LEDGER swaps the ledger file; MR002_POSTX is overwritten
% by carMR002Eref anyway) and restored afterwards
env = {'MR001_LEDGER', 'MR002_POSTX'}; old = cell(size(env));
for k = 1:numel(env), old{k} = getenv(env{k}); setenv(env{k}, ''); end
restoreEnv = onCleanup(@() restoreEnvVars(env, old)); %#ok<NASGU>
ws = warning('off', 'all'); restoreWarn = onCleanup(@() warning(ws)); %#ok<NASGU>
rep = fullfile(root, 'reports', 'MR002F');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
F = load(fullfile(rep, 'solve_front_car_r77_act75v3.mat'), 'hp'); R = load(fullfile(rep, 'solve_rear_car_r78_act65v3.mat'), 'hp');
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
[car, spr] = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
end

function restoreEnvVars(env, old)
for k = 1:numel(env), setenv(env{k}, old{k}); end
end

function spec = toySpec(E)
spec = struct('id', 'MR999Z', 'parent', 'none', 'reason', 'test spec', 'status', 'branch', 'entries', {E}, ...
              'dataFiles', struct('name', {}, 'path', {}, 'sha256', {}));
end

function m = errorMessage(f)
m = '';
try, f(); catch e, m = e.message; end
end

function L = leafPaths(v, p)
% the leaf notion of buildCar: scalar structs with fields are opened, row struct arrays opened by index
if isstruct(v) && isscalar(v) && ~isempty(fieldnames(v))
    L = {}; f = fieldnames(v);
    for k = 1:numel(f)
        if isempty(p), q = f{k}; else, q = [p '.' f{k}]; end
        L = [L, leafPaths(v.(f{k}), q)]; %#ok<AGROW>
    end
elseif isstruct(v) && numel(v) > 1 && isrow(v) && ~isempty(fieldnames(v))
    L = {};
    for k = 1:numel(v), L = [L, leafPaths(v(k), sprintf('%s(%d)', p, k))]; end %#ok<AGROW>
else
    L = {p};
end
end

function writeText(f, txt)
fid = fopen(f, 'w'); fwrite(fid, txt, 'char'); fclose(fid);
end

function h = sha256(txt)
% independent of buildCar's own: Java MessageDigest on the LF text
md = java.security.MessageDigest.getInstance('SHA-256');
md.update(uint8(strrep(txt, sprintf('\r\n'), newline)));
h = lower(reshape(dec2hex(typecast(md.digest(), 'uint8'), 2).', 1, []));
end

function c = stripComments(code)
c = regexprep(code, '%[^\n]*', '');
end

function c = stripStrings(code)
% text literals out (MR002F.m has no transpose operator): doubled quotes first, then '...'
c = regexprep(strrep(code, '''''', ''), '''[^''\n]*''', '''''');
end
