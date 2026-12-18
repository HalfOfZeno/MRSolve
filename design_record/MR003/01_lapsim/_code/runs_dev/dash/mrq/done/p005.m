format compact
x = setdiff(Q.lab, Fs.lab); disp(x'); x2 = setdiff(Fs.lab, Q.lab); disp(x2');
fprintf('Fe in Q: %d of %d; Fe in gtable %d; Fe in Q.table %d; Fe in R.members %d\n', nnz(ismember(Fe.lab, Q.lab)), numel(Fe.lab), nnz(ismember(Fe.lab, Q.gtable.member)), nnz(ismember(Fe.lab, Q.table.member)), nnz(ismember(Fe.lab, r62.R.members.member)));
fprintf('gtable order == Q.lab order: %d\n', isequal(Q.gtable.member(:), Q.lab(:)));
[~, ia] = ismember(Fe.lab, Q.lab); fprintf('max |X diff| Fe vs Q nodes over elements: %.3g\n', max(max(abs(Fe.X(Fe.E(:, 1), :) - Q.X(Q.E(ia, 1), :)))));
k = find(strcmp(Q.lab, 'PL-PU')); fprintf('PL-PU: util row max %.4f, table util %.4f, utilEnd max %s, utilTip %.4f, butil max %.4f\n', max(Q.util(k, :)), Q.table.util(strcmp(Q.table.member, 'PL-PU')), mat2str(max(squeeze(Q.utilEnd(k, :, :)), [], 2)', 4), max(Q.utilTip(k, :)), max(Q.butil(k, :)));
L61 = load(fullfile(R0,'runs','_dev','frame2','r6p1_final.mat')); r61 = L61.r61; disp(fieldnames(r61)'); try, disp(fieldnames(r61.o.Q)'); catch e, disp(e.message); end
L6 = whos('-file', fullfile(R0,'runs','_dev','frame2','r6_final.mat')); disp({L6.name});
ts = readlines(fullfile(R0,'runs','_dev','frame','bfeR3Solve.m')); for j = 1:numel(ts), if contains(ts(j), {'split', 'viewFree', 'pickupTest', 'planAngle', 'zeroModes'}), s2 = ts(j); if strlength(s2) > 260, s2 = extractBefore(s2, 260) + ' ...'; end, fprintf('S%3d: %s\n', j, s2); end, end
for fn = {'c046', 'c047'}, ts = readlines(fullfile(R0,'runs','_dev','mrq','out',[fn{1} '.txt'])); for j = 1:numel(ts), if contains(ts(j), {'clearance', 'FINAL', 'post tube', 'elements'}), fprintf('%s: %s\n', fn{1}, ts(j)); end, end, end
disp('--- resF.report.metrics'); disp(V.resF.report.metrics); disp('--- actuation fields'); disp(fieldnames(V.resF.report.actuation)'); disp(V.resF.direct.before); disp(V.resF.gate.metrics);
disp('--- VV.front.old / new fields'); disp(fieldnames(V.VV.front.old)'); disp(fieldnames(V.VV.front.new)'); disp(fieldnames(V.VV.front.cornerNew)'); disp(fieldnames(V.VV.front.rp)');
Co = load(fullfile(R0, V.resR.outputsPath)); disp(fieldnames(Co.out)'); disp(Co.out.rear); disp(Co.out.cv); disp(fieldnames(Co.out.solve.rear)'); disp(Co.out.direct); disp(Co.out.recheck);
disp(A.check.front.points); disp(A.check.frontMetrics.hostPivot);
for k = 1:4, j = ED.joint(k); fprintf('joint %s node %s Vr %.0f (%s) Vd %.0f (%s) sSp %.1f Fy %.1f arm %g\n', j.name, j.node, j.Vr, j.caseR, j.Vd, j.caseD, j.sSp, j.Fy, j.arm); end
for k = 1:3, j = ED.strip(k); fprintf('strip %s L %.0f Nc %.0f (%s) Pcr %.0f ub %.3f ua %.3f sec %.1f allow %.1f\n', j.name, j.L, j.Nc, j.case, j.Pcr, j.ub, j.ua, j.sec, j.secAllow); end
for k = 1:2, j = ED.fbolt(k); fprintf('fbolt %s Vr %.0f (%s) Vd %.0f (%s) Fy %.1f\n', j.name, j.Vr, j.caseR, j.Vd, j.caseD, j.Fy); end
for k = 1:2, j = ED.ft(k); fprintf('ft %s mass %.3f uStub %.3f (%s) uStrut %.3f (%s) uw %s\n', j.name, j.mass, j.uStub, j.caseStub, j.uStrut, j.caseStrut, mat2str(j.uw, 3)); end
d = dir(fullfile(R0,'runs','_dev','cadpack','engine_diff','engine_diff_mounts.md')); fprintf('ed md %d bytes\n', d.bytes); d = dir(fullfile(R0,'runs','_dev','cadpack','tabs_r6p2','tabs.md')); fprintf('tabs md %d bytes\n', d.bytes);
ts = readlines(fullfile(R0,'runs','_dev','cadpack','engine_diff','engine_diff_mounts.md')); for j = 1:numel(ts), if startsWith(ts(j), '#'), fprintf('%3d %s\n', j, ts(j)); end, end
