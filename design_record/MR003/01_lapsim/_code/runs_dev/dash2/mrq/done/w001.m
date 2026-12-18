format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0);
s = splitlines(string(fileread(fullfile(R0,'scoring','fsScoreCar.m'))));
k = find(~startsWith(strtrim(s), '%') & (contains(s, 'function') | contains(s, '(c') & contains(s, 'ctx') | contains(s, 'runEvent') | contains(s, 'lap') | contains(s, 'Times') | contains(s, 'times')));
for j = k', fprintf('%d: %s\n', j, strtrim(s(j))); end
d = dir(fullfile(R0,'scoring','*.m')); disp({d.name});
