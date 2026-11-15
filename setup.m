function root = setup(verbose)
%SETUP Put MRSolve on the MATLAB path (everything except archive/, .git/, runs/, jobs/). The repo folder keeps its
% historical name FSAE_SimSuite (it is the linked folder on the team laptop).
%   setup            adds the suite to the path
%   root = setup     also returns the suite root folder
%   setup(true)      prints what was added
% Run once per MATLAB session (or add to startup.m). Safe to call repeatedly.
if nargin < 1, verbose = false; end
root = fileparts(mfilename('fullpath'));
p = strsplit(genpath(root), pathsep);
keep = ~cellfun(@isempty, p) & ~contains(p, [filesep 'archive']) & ~contains(p, [filesep '.git']) ...
    & ~startsWith(p, fullfile(root, 'runs')) & ~startsWith(p, fullfile(root, 'jobs'));
addpath(p{keep});
if verbose
    fprintf('MRSolve on path: %s (%d folders)\n', root, nnz(keep));
end
end
