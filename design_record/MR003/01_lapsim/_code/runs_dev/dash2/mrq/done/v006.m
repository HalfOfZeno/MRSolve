format compact; clear functions; rehash;
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code');
for t = {'test_page_export', 'test_page_corners'}
    r = runtests(fullfile(C2, [t{1} '.m']));
    fprintf('%s: passed %d failed %d incomplete %d (%.0f s)\n', t{1}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), sum([r.Duration]));
end
d = dir(fullfile(R0, '**', '*CAD_package_index*')); for k = 1:numel(d), fprintf('index: %s\n', fullfile(d(k).folder, d(k).name)); end
d = dir(fullfile('C:\Users\yoges\Documents', '*')); disp({d([d.isdir]).name});
L = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); r = L.r62; disp(fieldnames(r)'); if isfield(r, 'I'), disp(fieldnames(r.I)'); try, disp(r.I.src), catch, end, end
d = dir(fullfile(R0,'runs','_dev','frame2','*inputs*.mat')); for k = 1:numel(d), fprintf('%s %s\n', d(k).name, d(k).date); end
d = dir(fullfile(R0,'runs','_dev','frame2','ie*')); for k = 1:numel(d), fprintf('%s %s\n', d(k).name, d(k).date); end
s = splitlines(string(fileread(fullfile(R0,'tests','app','test_viz_readonly.m')))); fprintf('%s\n', s);
