format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0);
[st, tx] = system('start "MRSolve dashboard MR003A" matlab -nosplash -r "cd(''C:\Users\yoges\Documents\FSAE_SimSuite''); setup; app = MRSolve([], ''20261119T220345_e826f7'');"'); fprintf('launch status %d %s\n', st, tx);
q1 = load(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat'), 'ko5'); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat'));
d1 = dir(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat')); d2 = dir(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat')); fprintf('r6_inputs %s | ie_revG %s | fields of ie_revG: %s\n', d1.date, d2.date, strjoin(fieldnames(q2), ' '));
a = q1.ko5.ie; b = q2.ie;
for k = 1:max(numel(a), numel(b))
    na = ''; nb = ''; sa = []; sb = []; dm = NaN; ra = NaN; rb = NaN;
    if k <= numel(a), na = a(k).name; sa = size(a(k).P); ra = a(k).r(1); end
    if k <= numel(b), nb = b(k).name; sb = size(b(k).P); rb = b(k).r(1); end
    if isequal(sa, sb) && ~isempty(sa), dm = max(abs(double(a(k).P(:)) - double(b(k).P(:)))); end
    fprintf('%2d %-50s %s r %g | %-50s %s r %g | dmax %.2f\n', k, na, mat2str(sa), ra, nb, mat2str(sb), rb, dm);
end
