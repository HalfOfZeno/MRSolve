L = splitlines(string(fileread(which('frameFE')))); 
ix = find(contains(L, 'Tr{') | contains(L, 'function') | contains(L, 'role') | contains(L, 'pin', 'IgnoreCase', true) | contains(L, 'LNK')); ix = unique(ix);
for k = ix(:)', fprintf('%4d: %s\n', k, extractBefore(L(k) + " ", min(strlength(L(k)) + 1, 400))); end
L = splitlines(string(fileread(which('frameLoadCasesFE')))); for k = 111:141, fprintf('%4d: %s\n', k, L(k)); end
disp(car5.powertrain.driveline)
% diff cloud profile about the axis
K = ko5.rearKO; P = K(1).P; c = [1626.2 251.8]; r = hypot(P(:,1) - c(1), P(:,3) - c(2));
yb = -165:5:160; fprintf('diff profile  Y: rmin rmax n\n');
for k = 1:numel(yb) - 1, m = P(:,2) >= yb(k) & P(:,2) < yb(k + 1); if any(m), fprintf('%5d..%5d: %6.1f %6.1f %d\n', yb(k), yb(k + 1), min(r(m)), max(r(m)), nnz(m)); end, end
P = K(2).P; r = hypot(P(:,1) - c(1), P(:,3) - c(2)); fprintf('sprocket r %.1f..%.1f centre %.1f %.1f\n', min(r), max(r), mean(P(:,1)), mean(P(:,3)));
% STEP cylinders
fl = {'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\DVT-DIFF-A-1.STEP', 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\EngineMounting.STEP'};
for q = 1:2
    s = fileread(fl{q}); s = regexprep(s, '\s+', ''); fprintf('\n%s\n', fl{q});
    u = regexp(s, 'SI_UNIT\([^)]*\)', 'match'); disp(unique(u));
    pn = regexp(s, 'PRODUCT\(''([^'']*)''', 'tokens'); pn = [pn{:}]; disp(unique(pn));
    cp = regexp(s, '#(\d+)=CARTESIAN_POINT\(''[^'']*'',\(([-\d.E+]+),([-\d.E+]+),([-\d.E+]+)\)\)', 'tokens'); cp = vertcat(cp{:}); cpm = containers.Map(cp(:,1), num2cell(str2double(cp(:,2:4)), 2));
    dr = regexp(s, '#(\d+)=DIRECTION\(''[^'']*'',\(([-\d.E+]+),([-\d.E+]+),([-\d.E+]+)\)\)', 'tokens'); dr = vertcat(dr{:}); drm = containers.Map(dr(:,1), num2cell(str2double(dr(:,2:4)), 2));
    ax = regexp(s, '#(\d+)=AXIS2_PLACEMENT_3D\(''[^'']*'',#(\d+),#(\d+),', 'tokens'); ax = vertcat(ax{:}); axm = containers.Map(ax(:,1), num2cell(ax(:,2:3), 2));
    cy = regexp(s, 'CYLINDRICAL_SURFACE\(''[^'']*'',#(\d+),([-\d.E+]+)\)', 'tokens'); cy = vertcat(cy{:});
    allp = str2double(cp(:,2:4)); fprintf('bbox %s .. %s, %d cylinders\n', mat2str(round(min(allp), 1)), mat2str(round(max(allp), 1)), size(cy, 1));
    T = zeros(size(cy, 1), 7);
    for k = 1:size(cy, 1), a = axm(cy{k, 1}); T(k, :) = [str2double(cy{k, 2}), cpm(a{1}), drm(a{2})]; end
    T(:, 5:7) = abs(T(:, 5:7)); T = round(T, 2); [U, ~, j] = unique(T(:, [1 5 6 7]), 'rows'); 
    for k = 1:size(U, 1), m = find(j == k); o = T(m, 2:4); fprintf('R %7.2f dir %s n=%d  loc min %s max %s\n', U(k, 1), mat2str(U(k, 2:4)), numel(m), mat2str(round(min(o, [], 1), 1)), mat2str(round(max(o, [], 1), 1))); end
end
