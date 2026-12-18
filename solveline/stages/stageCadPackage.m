function out = stageCadPackage(spec, in, rc)
%STAGECADPACKAGE Stage 'CAD package manifest' (20 Nov 2026): IMPORTS the manifest of a CAD hand-over package (every
% file with its size and hash), the package index (its number tables, file table and the numbered flag list, word for
% word) and the record counts of each skeleton CSV, for the dashboard page pageExport. It writes nothing and exports
% nothing: the package was made by the export jobs; this stage only records what is in it.
%
%   def = stageCadPackage()               stage definition
%   out = stageCadPackage(spec, in, rc)   run it
%
% OPTIONS
%   .packageDir  folder of the package (REQUIRED: the package lives outside the checkout, e.g. on the team drive)
%   .indexFile   the package index, markdown (default: the first *index*.md / *README*.md in packageDir; '' = none)
%   .sourceDir   folder searched (recursively) for the working copy each package file was made from; a package file is
%                compared by content hash with the working file of the same name when exactly one exists
%                (default <codeRoot>/runs/_dev/cadpack; '' = no comparison)
% OUTPUT out: .specId .specHash .packageDir .index (file, title, sections) .files (struct array: path folder name bytes
%   modified md5 kind source sameAsSource) .tables (the index tables) .flags (the numbered / bulleted items of the index:
%   section group no title text) .skeletons (per skeleton CSV: file, counts by record tag) .totals
if nargin == 0, out = definition(); return, end
rc.progress(0, 'listing the package');
pd = in.packageDir;
d = dir(fullfile(pd, '**', '*')); d = d(~[d.isdir]);
if isempty(d), error('MRSolve:cadPackage:empty', 'No files in the package folder %s.', pd); end
full = fullfile({d.folder}, {d.name});
[~, man] = slHashFiles(full, pd);                              % content hashes (text files: line endings normalised)
src = {};
if ~isempty(in.sourceDir)
    s = dir(fullfile(in.sourceDir, '**', '*')); s = s(~[s.isdir]); src = fullfile({s.folder}, {s.name}); srcName = {s.name};
end
F = struct('path', {}, 'folder', {}, 'name', {}, 'bytes', {}, 'modified', {}, 'md5', {}, 'kind', {}, 'source', {}, 'sameAsSource', {});
skel = struct('file', {}, 'counts', {});
for k = 1:numel(d)
    rel = relName(full{k}, pd);
    m = man(strcmp({man.path}, rel));
    [~, ~, ex] = fileparts(d(k).name);
    sFile = ''; same = NaN;
    if ~isempty(src)
        j = find(strcmpi(srcName, d(k).name));
        if isscalar(j)
            [~, ms] = slHashFiles(src(j), in.sourceDir);
            sFile = relName(src{j}, rc.codeRoot); same = double(strcmp(ms.md5, m.md5));
        elseif numel(j) > 1
            hit = false(1, numel(j));
            for q = 1:numel(j), [~, ms] = slHashFiles(src(j(q)), in.sourceDir); hit(q) = strcmp(ms.md5, m.md5); end
            if any(hit), sFile = relName(src{j(find(hit, 1))}, rc.codeRoot); same = 1;
            else, sFile = sprintf('%d working files of this name, none identical', numel(j)); same = 0; end
        end
    end
    F(k) = struct('path', rel, 'folder', strrep(fileparts(rel), '\', '/'), 'name', d(k).name, 'bytes', d(k).bytes, ...
        'modified', char(datetime(d(k).datenum, 'ConvertFrom', 'datenum', 'Format', 'yyyy-MM-dd HH:mm')), 'md5', m.md5, ...
        'kind', lower(strrep(ex, '.', '')), 'source', sFile, 'sameAsSource', same);
    if strcmpi(ex, '.csv') && contains(lower(d(k).name), 'skeleton')
        S = slSkeletonRead(full{k}); skel(end + 1) = struct('file', rel, 'counts', S.counts); %#ok<AGROW>
    end
    rc.progress(0.8 * k / numel(d), d(k).name);
end
[~, o] = sort({F.path}); F = F(o);

idx = struct('file', '', 'title', '', 'sections', {{}});
tables = struct('section', {}, 'sub', {}, 'columns', {}, 'rows', {});
flags = struct('section', {}, 'group', {}, 'no', {}, 'title', {}, 'text', {});
if ~isempty(in.indexFile)
    M = slMdRead(in.indexFile);
    idx = struct('file', relName(in.indexFile, pd), 'title', M.title, 'sections', {M.sections});
    tables = M.tables; flags = M.items;
end

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.packageDir = strrep(pd, '\', '/'); out.sourceDir = relName(in.sourceDir, rc.codeRoot);
out.index = idx; out.files = F; out.tables = tables; out.flags = flags; out.skeletons = skel;
out.totals = struct('nFiles', numel(F), 'bytes', sum([F.bytes]), 'nWithSource', nnz(~isnan([F.sameAsSource])), ...
    'nSameAsSource', nnz([F.sameAsSource] == 1), 'nDifferent', nnz([F.sameAsSource] == 0));
rc.progress(1, sprintf('%d files', numel(F)));
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'cadPackage';
def.deps = {'fn:slSkeletonRead', 'fn:slMdRead'};
def.needs = {};
def.options = {'packageDir', 'indexFile', 'sourceDir'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~isfield(sopts, 'packageDir') || isempty(sopts.packageDir)
    error('MRSolve:cadPackage:packageDir', 'Stage cadPackage needs stageOpts.cadPackage.packageDir (the folder of the CAD package).');
end
pd = char(sopts.packageDir); pd = regexprep(pd, '[\\/]+$', '');
if ~isfolder(pd), error('MRSolve:cadPackage:packageDir', 'CAD package folder not found: %s', pd); end
if isfield(sopts, 'indexFile')
    ix = char(sopts.indexFile);
else
    ix = '';
    c = [dir(fullfile(pd, '*index*.md')); dir(fullfile(pd, '*README*.md'))];
    if ~isempty(c), ix = fullfile(c(1).folder, c(1).name); end
end
if ~isempty(ix) && ~isfile(ix), error('MRSolve:cadPackage:file', 'Package index not found: %s', ix); end
if isfield(sopts, 'sourceDir'), sd = char(sopts.sourceDir); else, sd = fullfile(rc.codeRoot, 'runs', '_dev', 'cadpack'); end
if ~isempty(sd) && ~isfolder(sd), error('MRSolve:cadPackage:file', 'Working-copy folder not found: %s', sd); end
d = dir(fullfile(pd, '**', '*')); d = d(~[d.isdir]);
if isempty(d), error('MRSolve:cadPackage:empty', 'No files in the package folder %s.', pd); end
files = fullfile({d.folder}, {d.name});
srcKey = '';
if ~isempty(sd)
    s = dir(fullfile(sd, '**', '*')); s = s(~[s.isdir] & ismember(lower({s.name}), lower({d.name})));
    if ~isempty(s), srcKey = slHashFiles(fullfile({s.folder}, {s.name}), sd); end
end
in = struct('packageDir', pd, 'indexFile', ix, 'sourceDir', sd);
key = struct('package', slHashFiles(files, pd), 'source', srcKey);
end

function g = gate(out)
t = out.totals; w = {};
if t.nDifferent > 0
    f = out.files([out.files.sameAsSource] == 0);
    w{1} = sprintf('%d package files differ from their working copy: %s', t.nDifferent, strjoin({f.name}, ', '));
end
ok = t.nFiles > 0;
g = struct('pass', ok, 'message', sprintf('CAD package: %d files, %.1f MB; index %s; %d flag items; %d of %d compared files equal their working copy', ...
    t.nFiles, t.bytes / 1e6, tern(isempty(out.index.file), 'none', out.index.file), numel(out.flags), t.nSameAsSource, t.nWithSource), ...
    'metrics', t, 'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'nFiles', out.totals.nFiles, 'bytes', out.totals.bytes, 'nFlagItems', numel(out.flags), ...
    'nNumberedFlags', nnz(~isnan([out.flags.no])), 'nDifferentFromSource', out.totals.nDifferent, 'index', out.index.file);
end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end

function t = tern(c, a, b)
if c, t = a; else, t = b; end
end
