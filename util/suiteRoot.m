function r = suiteRoot()
%SUITEROOT The MRSolve repository root (the folder that holds setup.m), from this file's own location (15 Nov 2026).
% Replaces five local copies that each counted their own folder depth (opt/, opt/ranked/, report/).
r = fileparts(fileparts(mfilename('fullpath')));
end
