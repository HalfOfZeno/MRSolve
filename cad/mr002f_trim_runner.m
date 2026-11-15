function nxt = mr002f_trim_runner(i0, tmax)
%MR002F_TRIM_RUNNER (6 Nov 2026) end trims on the open MR002F_TubeFrame weldment, through the SOLIDWORKS API.
% Plan: reports/MR002F/CAD/MR002F_trimplan.txt, one line per tube: <member>;<boundary1>,<boundary2>,... (members are the
% structural-member features SM_<name>). InsertWeldmentTrimFeature2 never keeps its feature in SOLIDWORKS 2025, so the
% selection form is used: bodies to trim with mark 1, boundary bodies with mark 2, InsertWeldmentTrimFeature(4 = end trim).
% Runs from line i0 until tmax seconds have passed; returns the next line to do (0 = finished). Log: MR002F_trim_log.txt.
root = [fullfile(suiteRoot(), 'reports', 'MR002F', 'CAD') filesep];   % 15 Nov 2026: no absolute path (repo folder rename)
L = strtrim(splitlines(fileread([root 'MR002F_trimplan.txt']))); L = L(~cellfun(@isempty, L));
sw = actxserver('SldWorks.Application'); d = invoke(sw, 'ActiveDoc'); fm = get(d, 'FeatureManager'); smg = get(d, 'SelectionManager');
fid = fopen([root 'MR002F_trim_log.txt'], 'a'); t0 = tic; nxt = 0;
for i = i0:numel(L)
    if toc(t0) > tmax, nxt = i; break, end
    p = strsplit(L{i}, ';'); m = p{1}; bn = strsplit(p{2}, ',');
    if ~isempty(invoke(d, 'FeatureByName', ['TR_' m])), fprintf(fid, '%d %s already trimmed\n', i, m); continue, end
    tb = bodiesOf(d, ['SM_' m]); bb = {};
    for k = 1:numel(bn), bb = [bb, bodiesOf(d, ['SM_' bn{k}])]; end %#ok<AGROW>
    if isempty(tb) || isempty(bb), fprintf(fid, '%d %s SKIPPED (bodies missing)\n', i, m); continue, end
    invoke(d, 'ClearSelection2', true);
    s1 = invoke(smg, 'CreateSelectData'); set(s1, 'Mark', int32(1)); s2 = invoke(smg, 'CreateSelectData'); set(s2, 'Mark', int32(2));
    for k = 1:numel(tb), invoke(tb{k}, 'Select2', true, s1); end
    for k = 1:numel(bb), invoke(bb{k}, 'Select2', true, s2); end
    n0 = invoke(d, 'GetFeatureCount'); f = invoke(fm, 'InsertWeldmentTrimFeature', int32(4)); n1 = invoke(d, 'GetFeatureCount');
    invoke(d, 'ClearSelection2', true);
    if ~isempty(f) && n1 > n0
        try, set(f, 'Name', ['TR_' m]); catch, end
        fprintf(fid, '%d %s OK (%d boundaries)\n', i, m, numel(bb));
    else
        fprintf(fid, '%d %s FAILED against %s\n', i, m, p{2});
    end
end
fclose(fid);
end

function B = bodiesOf(d, fname)
% the current solid bodies of a feature (through its faces; bodies change identity after every trim)
B = {}; f = invoke(d, 'FeatureByName', fname); if isempty(f), return, end
fc = invoke(f, 'GetFaces'); if ~iscell(fc), return, end
nm = {};
for k = 1:numel(fc)
    b = invoke(fc{k}, 'GetBody'); n = get(b, 'Name');
    if ~any(strcmp(nm, n)), nm{end + 1} = n; B{end + 1} = b; end %#ok<AGROW>
end
end
