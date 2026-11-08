function h = slRandHex(n)
%SLRANDHEX n random lower-case hex characters (n <= 32) from a fresh java.util.UUID.
%
%   h = slRandHex(8)
%
% For unique temp-file names and ids. It does NOT touch MATLAB's global random stream (rand / rng), so a solver's
% seeded random numbers are the same whether or not the run infrastructure made ids in between.
if n > 32, error('MRSolve:args', 'slRandHex: n must be <= 32.'); end
u = strrep(char(java.util.UUID.randomUUID().toString()), '-', '');
h = lower(u(1:n));
end
