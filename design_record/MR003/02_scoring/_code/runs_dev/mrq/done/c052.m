TD2 = fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2'); ts = readlines(fullfile(TD2, 'bfeExportSkeletonTabs.m')); for j = 139:166, s2 = ts(j); if strlength(s2) > 330, s2 = extractBefore(s2, 330) + ' ...'; end, fprintf('X%3d: %s\n', j, s2); end
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62; gt = r62.o.Q.gtable; disp(gt.Properties.VariableNames); disp(gt(r62.gq, :));
c = readlines(fullfile(TD2, 'MR003_frame_r6p2_skeleton.csv')); g = c(startsWith(c, 'GUSSET')); fprintf('%d GUSSET rows\n', numel(g)); for j = 1:numel(g), fprintf('%s\n', g(j)); end
m = c(startsWith(c, 'META')); for j = 1:numel(m), s2 = m(j); if strlength(s2) > 200, s2 = extractBefore(s2, 200) + ' ...'; end, fprintf('%s\n', s2); end
t = c(startsWith(c, 'TAB')); for j = 1:numel(t), fprintf('%s\n', t(j)); end
