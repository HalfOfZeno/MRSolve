d = dir(fullfile(R0, '**', '*ashboard*')); d = d(~contains({d.folder}, [filesep '.git']));
for k = 1:min(numel(d), 60), fprintf('%s  %s  %d  %s\n', d(k).date, fullfile(strrep(d(k).folder, R0, '.'), d(k).name), d(k).bytes, string(d(k).isdir)); end
fprintf('%d matches\n', numel(d));
[st_, ou_] = system('git -C "C:\Users\yoges\Documents\FSAE_SimSuite" status --short | findstr /I dashboard'); disp(ou_);
[st_, ou_] = system('git -C "C:\Users\yoges\Documents\FSAE_SimSuite" log -5 --format="%h %ad %s" --date=short'); disp(ou_);
if isfile(fullfile(h10, 'R06A_solve.txt')), tt = readlines(fullfile(h10, 'R06A_solve.txt')); ii = find(startsWith(tt, 'cap 2.8')); for j = ii', fprintf('%s\n%s\n', tt(j), extractBefore(tt(j + 1) + blanks(1), min(strlength(tt(j + 1)) + 1, 200))); end, jj = find(startsWith(strtrim(tt), 'rear actuation')); if numel(jj) > 1, fprintf('%s\n', extractBefore(tt(jj(2)) + blanks(1), min(strlength(tt(jj(2))) + 1, 900))); end, end
type(fullfile(R0, 'runs', '_dev', 'mex', 'mrq', 'heartbeat.txt'));
