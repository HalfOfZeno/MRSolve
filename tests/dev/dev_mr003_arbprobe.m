% dev_mr003_arbprobe (3 Nov 2026): landscape of the MMM trimmed limit over the ARB box for the worst stage-1f sample,
% reduced one-sided MMM grid (beta -2:10, 14 delta) - checks that an inner ARB optimum is well posed before 1h.
warning('off','all'); L = load('tests/results/tmp_lowcar.mat'); c = carDerive(L.c, 'standard');
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
aF = bnd('setup.arbFront_NmPerDeg'); aR = bnd('setup.arbRear_NmPerDeg'); fprintf('ARB box F %s R %s\n', mat2str(aF), mat2str(aR));
gF = linspace(aF(1), aF(2), 5); gR = linspace(aR(1), aR(2), 5); A = nan(5);
dm = min(40, max(12, ceil(1.25 * rad2deg(c.geometry.wheelbase_m * 2 * 9.81 / 15^2))));   % yawMomentDiagram's own steer span
tic
for i = 1:5, for j = 1:5
    cc = c; cc.setup.arbFront_NmPerDeg = gF(i); cc.setup.arbRear_NmPerDeg = gR(j);
    m = yawMomentDiagram(cc, 15, struct('beta_deg', -2:1:10, 'delta_deg', linspace(-dm, 1, 14))); A(i, j) = m.ayMaxTrim_g;
end, end
fprintf('%.0f s\n', toc); disp(array2table(round(A, 4), 'RowNames', compose('F%.0f', gF), 'VariableNames', compose('R%.0f', gR)));
save('tests/results/arbprobe.mat', 'A', 'gF', 'gR');
