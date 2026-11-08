function root = slRoot()
%SLROOT Repository root of MRSolve: the folder above solveline/, found from this file's own location.
%
%   root = slRoot()      absolute path, char
%
% It reads no environment variable and no current folder, so every caller (interactive session, the job-queue worker,
% a pool worker) resolves the same root for the same checkout.
root = fileparts(fileparts(mfilename('fullpath')));
end
