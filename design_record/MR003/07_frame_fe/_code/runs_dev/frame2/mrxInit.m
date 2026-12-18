% mrxInit: (re)build the private workspace of mrx after the user's session cleared it (18 Nov 2026, SHADOW frame2)
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; rd = fullfile(R0, 'runs', '_dev'); F2 = fullfile(rd, 'frame2'); h10 = fullfile(rd, 'hosts10'); mxd = fullfile(rd, 'mex');
load(fullfile(F2, 'r6_inputs.mat'));   % I5 car5 LC5 mounts0 ko5 aeroO
if ~contains(path, F2), addpath(fullfile(rd, 'frame')); addpath(F2, '-begin'); end
