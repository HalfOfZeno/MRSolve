format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code');
[st, tx] = system('git status --short'); disp(tx);
s = splitlines(string(fileread(fullfile(R0,'solveline','runSolveline.m')))); k = find(contains(s, 'registry')); for j = k', fprintf('%d: %s\n', j, strtrim(s(j))); end
s = splitlines(string(fileread(fullfile(R0,'app','MRSolve.m')))); k = find(contains(s, 'IMPLEMENTED') | contains(s, 'PAGES ') | contains(s, 'function ') ); for j = k', fprintf('%d: %s\n', j, strtrim(s(j))); end
d = dir(fullfile(R0,'app','pages')); disp({d.name});
d = dir(fullfile(R0,'tests','app')); disp({d.name});
d = dir(fullfile(R0,'solveline','view*.m')); disp({d.name});
d = dir(fullfile(R0,'runs')); d = d([d.isdir]); disp({d(max(1,end-8):end).name});
[st, tx] = system('tasklist /FI "IMAGENAME eq MATLAB.exe" /FO CSV'); disp(tx);
