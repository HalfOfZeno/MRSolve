% Final skeleton: keep a GUSSET row only where that END of the member is overstressed (Q.utilEnd > 1), one row per physical pair; copy the package
Q = r62.o.Q; gt = Q.gtable; cen = r62.Ms.centreNames; ue = max(Q.utilEnd, [], 3); Fe = bfeBuild(r62.Me);
keep = strings(0, 1); nEnds = 0;
for e = find(r62.gq)'
    p = strsplit(gt.member{e}, '-'); nm = cell(1, 2);
    for k = 1:2, s = p{k}; if any(strcmp(cen, s)), nm{k} = s; elseif endsWith(s, '_'), nm{k} = [s(1:end - 1) '_R']; else, nm{k} = [s '_L']; end, end
    mem = [nm{1} '-' nm{2}];
    for en = 1:2
        if ue(e, en) <= 1, continue, end
        nEnds = nEnds + 1; x = Q.X(Q.E(e, en), :); [dmin, ni] = min(vecnorm(Fe.X - x, 2, 2)); s = Fe.names{ni};
        if any(strcmp(cen, s)), nn2 = s; elseif endsWith(s, '_'), nn2 = [s(1:end - 1) '_R']; else, nn2 = [s '_L']; end
        keep(end + 1) = string(nn2) + "," + string(mem); %#ok<SAGROW>
        if dmin > 0.01, fprintf('node match %s end %d: %.3f mm\n', mem, en, dmin); end
    end
end
src = fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2', 'MR003_frame_r6p2_skeleton.csv'); c = readlines(src); isG = startsWith(c, 'GUSSET'); g = c(isG); out = strings(0, 1); seen = strings(0, 1); used = false(numel(keep), 1);
for j = 1:numel(g)
    t = split(g(j), ','); key = t(2) + "," + t(3); k = find(keep == key);
    if isempty(k), continue, end
    used(k) = true; pr = sort([t(3) t(4)]); id = t(2) + "|" + pr(1) + "|" + pr(2);
    if any(seen == id), continue, end
    seen(end + 1) = id; out(end + 1) = g(j); %#ok<SAGROW>
end
fprintf('hot ends %d (sizer %d); GUSSET rows %d -> %d physical pairs; hot ends without a row: %s\n', nEnds, r62.hot, numel(g), numel(out), strjoin(keep(~used), ' ; '));
i1 = find(isG, 1); c2 = [c(1:i1 - 1); out(:); c(find(isG, 1, 'last') + 1:end)];
im = find(startsWith(c2, 'META,gusset_kg'), 1); c2(im) = sprintf('META,gusset_kg,%.2f (%d gusset pairs of 80 x 1.6 plates at %d overstressed member ends; 0.080 kg per pair; sizing counted %.2f kg for %d ends)', 0.08 * numel(out), numel(out), nEnds, 0.08 * r62.hot, r62.hot);
it = find(startsWith(c2, 'META,total_kg'), 1); c2(it) = sprintf('META,total_kg,%.2f (tubes %.2f + gusset pairs %.2f)', r62.tubeKg + 0.08 * numel(out), r62.tubeKg, 0.08 * numel(out));
PK = fullfile(R0, 'runs', '_dev', 'cadpack', 'frame'); fin = fullfile(PK, 'MR003_frame_r6p2_skeleton.csv'); writelines(c2, fin);
cc = readlines(fin); tg = {'META', 'PARAM', 'POINT', 'LINK', 'HOOP', 'MEMBER', 'TAB', 'GUSSET'}; for k = 1:numel(tg), fprintf('%s %d  ', tg{k}, nnz(startsWith(cc, tg{k} + ","))); end, fprintf('\n'); for j = 1:numel(out), fprintf('%s\n', out(j)); end
PD = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package'; TD2 = fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2');
cp = {fin, '1_frame'; fullfile(TD2, 'tabs.md'), '2_tabs'; fullfile(TD2, 'tabs.csv'), '2_tabs'; fullfile(TD2, 'pickup_loads_by_case.csv'), '2_tabs'};
for k = 1:size(cp, 1), [ok, msg] = copyfile(cp{k, 1}, fullfile(PD, cp{k, 2})); d = dir(cp{k, 1}); fprintf('%d %8d  %s -> %s %s\n', ok, d.bytes, d.name, cp{k, 2}, msg); end
copyfile(fin, fullfile(F2, 'MR003_frame_r6p2_skeleton.csv')); copyfile(fin, 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_frame_r6p2_skeleton.csv');
