% e029: debug the h11_setup lookup
addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11', '-begin'); rehash path; fprintf('exist %d | which %s | pwd %s\n', exist('h11_setup'), which('h11_setup'), pwd);
d = dir('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11\h11_*.m'); fprintf('%s\n', strjoin({d.name}, ' '));
p = path; fprintf('hosts11 on path: %d\n', contains(p, 'hosts11'));
