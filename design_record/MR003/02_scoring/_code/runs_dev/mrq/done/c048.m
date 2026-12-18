ts = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'bfeExportSkeletonTabs.m')); for j = [117:140 186:193], s2 = ts(j); if strlength(s2) > 330, s2 = extractBefore(s2, 330) + ' ...'; end, fprintf('X%3d: %s\n', j, s2); end
disp(H.axes); disp(H.points); try, disp(H.check); catch, end
T0 = tabPickupLoads(car5, LC5); T1 = tabPickupLoads(carN, LC5); pk = unique(T1.pickup, 'stable');
fprintf('%-10s %10s %10s  governing case (new)\n', 'pickup', 'old max N', 'new max N');
for k = 1:numel(pk), if ~endsWith(pk{k}, '_L'), continue, end
    a = T0(strcmp(T0.pickup, pk{k}), :); b = T1(strcmp(T1.pickup, pk{k}), :); [mb, ib] = max(b.F_N); fprintf('%-10s %10.0f %10.0f  %s (%s)\n', pk{k}, max(a.F_N), mb, b.case{ib}, b.kind{ib}); end
D = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tab_design.mat')); disp(fieldnames(D)'); try, disp(D.R(1)); catch, try, disp(D.R(1, :)); catch, end, end
c = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'tabs.csv')); for j = 1:min(numel(c), 6), s2 = c(j); if strlength(s2) > 400, s2 = extractBefore(s2, 400) + ' ...'; end, fprintf('%s\n', s2); end
c = readlines(fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs', 'MR003_frame_r6p1_skeleton_tabs.csv')); q = c(startsWith(c, 'TAB')); for j = 1:numel(q), fprintf('%s\n', q(j)); end
