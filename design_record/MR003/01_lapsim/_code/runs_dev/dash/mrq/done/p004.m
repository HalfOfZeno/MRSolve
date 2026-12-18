format compact
% recently modified files (which job is live)
d = dir(fullfile(R0,'runs','_dev','**','*')); d = d(~[d.isdir]); [~, i] = sort([d.datenum], 'descend'); d = d(i(1:25));
for k = 1:numel(d), fprintf('%s  %9d  %s\n', d(k).date, d(k).bytes, strrep(fullfile(d(k).folder, d(k).name), R0, '')); end
d = dir(fullfile(R0,'runs','*','run.json')); [~, i] = sort([d.datenum], 'descend'); d = d(i(1:3)); for k = 1:numel(d), fprintf('%s  %s\n', d(k).date, d(k).folder); end
d = dir(fullfile(R0,'**','*.m')); d = d(~contains({d.folder}, [filesep 'runs' filesep])); [~, i] = sort([d.datenum], 'descend'); d = d(i(1:12)); for k = 1:numel(d), fprintf('%s  %s\n', d(k).date, strrep(fullfile(d(k).folder, d(k).name), R0, '')); end
disp('--- Fe.M'); disp(Fe.M); disp('--- Fe.id fields'); f = fieldnames(Fe.id); disp(f(1:6)');
fprintf('sum A*L (mm3) Fe %.6g; tubeKg %.6f ; ratio %.6g\n', sum(Fe.A .* Fe.L), r62.tubeKg, r62.tubeKg / sum(Fe.A .* Fe.L));
disp(Fe.lab(1:10)'); disp(Fs.lab(end-25:end)'); disp(Fs.cls(end-25:end)');
disp('--- R.views'); disp(r62.R.views); disp('--- R.viewFree'); disp(r62.R.viewFree); disp('--- Ms.views'); disp(r62.Ms.views);
disp('--- Q.info.pickups'); disp(head(Q.info.pickups, 5)); disp(Q.info.cases(1)); disp({Q.info.cases.name}');
disp('--- R.info.CT'); disp(r62.R.info.CT);
A = load(fullfile(R0,'runs','_dev','cadpack','actuation','hp_F04G_R05B.mat'));
disp('--- check.front'); disp(A.check.front); disp('--- check.frontMetrics'); disp(A.check.frontMetrics); disp('--- check.frontLinks'); disp(A.check.frontLinks);
disp('--- check.rear'); disp(A.check.rear); disp('--- rearMetrics'); disp(A.check.rearMetrics); disp('--- rearLinks'); disp(A.check.rearLinks);
disp('--- hpFront parts'); for f = fieldnames(A.hpFront)', v = A.hpFront.(f{1}); if isstruct(v), fprintf('.%s\n', f{1}); disp(v); end, end
disp('--- hpRear.driveshaft'); disp(A.hpRear.driveshaft); disp(A.points); disp(A.axes);
V = load(fullfile(R0,'runs','_dev','cadpack','actuation','verify.mat'));
disp('--- VV.front'); disp(V.VV.front); disp('--- resF'); disp(V.resF.gate); disp(V.resF.report); disp(V.resF.direct); disp(V.resF.solve);
T = load(fullfile(R0,'runs','_dev','cadpack','tabs_r6p2','tab_design.mat'));
disp('--- tab R(1).U, g'); disp(T.R(1).U); disp(T.R(1).g); disp({T.R.pickup}); disp(T.EAR(1).U);
D = load(fullfile(R0,'runs','_dev','cadpack','engine_diff','ed_design.mat')); ED = D.ED;
disp('--- ED.chain'); disp(ED.chain); disp('--- cp'); disp(ED.cp); disp('--- strip'); disp(ED.strip(1)); disp('--- brg'); disp(ED.brg); disp('--- rbolt'); disp(ED.rbolt); disp('--- joint'); disp(ED.joint(1)); disp('--- fbolt'); disp(ED.fbolt(1)); disp('--- ft'); disp(ED.ft(1));
disp(ED.CLR); disp(ED.solY); disp(ED.TC); disp(ED.tbNames); disp(ED.LX); disp(ED.latNames);
