function id = slNewId()
%SLNEWID New run / job id: UTC timestamp + short hash, e.g. '20261108T143012_a1b2c3'.
%
%   id = slNewId()
%
% CONTRACT
%   - Sorts by creation time (the job queue is first in, first out on this name), second resolution, UTC.
%   - The 6 hex digits come from a fresh random UUID (slRandHex), so two ids made in the same second differ with
%     probability 1 - 2^-24 per pair; callers that create a folder from the id still check that it is new.
%   - It does NOT touch MATLAB's global random stream (rand / rng), so solver seeds stay reproducible.
t = datetime('now', 'TimeZone', 'UTC');
stamp = char(t, 'yyyyMMdd''T''HHmmss');
id = [stamp '_' slRandHex(6)];
end
