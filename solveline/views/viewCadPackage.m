function V = viewCadPackage(out)
%VIEWCADPACKAGE View payload of stage 'cadPackage' (stageCadPackage), schema 1 (20 Nov 2026): what the Export / CAD
% page shows.
%
%   V = viewCadPackage(out)
%   .schema 1 .stage .specId .specHash .packageDir .sourceDir .index (file title sections) .totals
%   .files      struct array: path folder name kind bytes modified md5 source sameAsSource ('yes' | 'NO' | '' = no
%               working copy of that name)
%   .folders    struct array: folder nFiles bytes
%   .flags      struct array: section group no (NaN = bullet) title text     the index's list items, word for word
%   .flagGroups struct array: section group nItems
%   .tables     struct array: section sub columns rows                       the index's tables, word for word
%   .skeletons  struct array: file counts (tag, n)
%   .summary    struct array: quantity value unit source
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'cadPackage', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'packageDir', out.packageDir, 'sourceDir', out.sourceDir, 'index', out.index, 'totals', out.totals);
F = out.files; same = repmat({''}, 1, numel(F));
same([F.sameAsSource] == 1) = {'yes'}; same([F.sameAsSource] == 0) = {'NO'};
V.files = struct('path', {F.path}, 'folder', {F.folder}, 'name', {F.name}, 'kind', {F.kind}, 'bytes', {F.bytes}, ...
    'modified', {F.modified}, 'md5', {F.md5}, 'source', {F.source}, 'sameAsSource', same);
[u, ~, j] = unique({F.folder}, 'stable');
V.folders = struct('folder', u, 'nFiles', num2cell(accumarray(j(:), 1)'), 'bytes', num2cell(accumarray(j(:), [F.bytes]')'));
V.flags = out.flags; V.tables = out.tables; V.skeletons = out.skeletons;
G = struct('section', {}, 'group', {}, 'nItems', {});
fl = out.flags;
if ~isempty(fl)
    key = strcat({fl.section}, '|', {fl.group}); [uk, ia, jk] = unique(key, 'stable');
    for k = 1:numel(uk), G(k) = struct('section', fl(ia(k)).section, 'group', fl(ia(k)).group, 'nItems', nnz(jk == k)); end
end
V.flagGroups = G;
t = out.totals; src = out.packageDir;
rows = {'package folder', out.packageDir, '', 'stage option packageDir'
    'package index', out.index.file, '', src
    'index title', out.index.title, '', out.index.file
    'files in the package', t.nFiles, 'files', src
    'size of the package', round(t.bytes / 1e6, 2), 'MB', src
    'working-copy folder compared', out.sourceDir, '', 'stage option sourceDir'
    'package files with a working copy of the same name', t.nWithSource, 'files', out.sourceDir
    'of these, identical in content', t.nSameAsSource, 'files', out.sourceDir
    'of these, DIFFERENT from the working copy', t.nDifferent, 'files', out.sourceDir
    'list items in the index (flags, measurements, model limits)', numel(fl), 'items', out.index.file
    'numbered flags in the index', nnz(~isnan([fl.no])), 'flags', out.index.file};
V.summary = cell2struct(rows, {'quantity', 'value', 'unit', 'source'}, 2);
end
