L = splitlines(string(fileread(which('frameFE')))); for k = [28:38 191:195 203:208], fprintf('%4d: %s\n', k, extractBefore(L(k) + " ", min(strlength(L(k)) + 1, 300))); end
s = fileread('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\DVT-DIFF-A-1.STEP'); s = regexprep(s, '\s+', '');
pn = regexp(s, 'PRODUCT\(''([^'']*)''', 'tokens'); pn = [pn{:}]; disp(unique(pn)');
en = regexp(s, '=([A-Z_0-9]+)\(', 'tokens'); en = [en{:}]; [u, ~, j] = unique(en); n = accumarray(j, 1); [n, o] = sort(n, 'descend'); for k = 1:min(25, numel(n)), fprintf('%s %d\n', u{o(k)}, n(k)); end
cp = regexp(s, '#(\d+)=CARTESIAN_POINT\(''[^'']*'',\(([-\d.E+]+),([-\d.E+]+),([-\d.E+]+)\)\)', 'tokens'); cp = vertcat(cp{:}); cpm = containers.Map(cp(:,1), num2cell(str2double(cp(:,2:4)), 2));
dr = regexp(s, '#(\d+)=DIRECTION\(''[^'']*'',\(([-\d.E+]+),([-\d.E+]+),([-\d.E+]+)\)\)', 'tokens'); dr = vertcat(dr{:}); drm = containers.Map(dr(:,1), num2cell(str2double(dr(:,2:4)), 2));
ax = regexp(s, '#(\d+)=AXIS2_PLACEMENT_3D\(''[^'']*'',#(\d+),#(\d+),', 'tokens'); ax = vertcat(ax{:}); axm = containers.Map(ax(:,1), num2cell(ax(:,2:3), 2));
for ty = {'CIRCLE', 'CYLINDRICAL_SURFACE'}
    cy = regexp(s, [ty{1} '\(''[^'']*'',#(\d+),([-\d.E+]+)\)'], 'tokens'); cy = vertcat(cy{:}); fprintf('%s: %d\n', ty{1}, size(cy, 1)); if isempty(cy), continue, end
    T = zeros(size(cy, 1), 7); for k = 1:size(cy, 1), a = axm(cy{k, 1}); T(k, :) = [str2double(cy{k, 2}), cpm(a{1}), drm(a{2})]; end
    T(:, 5:7) = abs(T(:, 5:7)); T = round(T, 2); save('runs\_dev\cadpack\engine_diff\diff_step_circles.mat', 'T');
    [U, ~, j] = unique(T(:, [1 5 6 7]), 'rows');
    for k = 1:size(U, 1), m = find(j == k); o = T(m, 2:4); if numel(m) < 2 && U(k,1) < 15, continue, end
        fprintf('R %7.2f dir %s n=%d  loc min %s max %s\n', U(k, 1), mat2str(U(k, 2:4)), numel(m), mat2str(round(min(o, [], 1), 1)), mat2str(round(max(o, [], 1), 1))); end
end
% where the suite places the diff
d = [dir('runs\_dev\**\*.m'); dir('structure\*.m'); dir('packaging\**\*.m'); dir('*.m')]; 
for k = 1:numel(d), f = fullfile(d(k).folder, d(k).name); try, t = fileread(f); catch, continue, end
    if contains(t, 'DVT-DIFF'), fprintf('%s\n', f); Lq = splitlines(string(t)); iq = find(contains(Lq, 'DVT-DIFF')); for q = iq(1:min(3, end))', fprintf('   %d: %s\n', q, extractBefore(Lq(q) + " ", min(strlength(Lq(q)) + 1, 300))); end, end, end
