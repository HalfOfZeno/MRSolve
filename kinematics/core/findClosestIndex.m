function idx = findClosestIndex(vec, val)
%FINDCLOSESTINDEX Index of the element of vec closest to val.
%
%   Prefer this over an exact-equality lookup (find(vec == val, 1)) when
%   locating a "nominal" point such as ride height, zero roll, or zero
%   lateral-g inside a swept vector. Exact floating-point equality is
%   fragile: it happens to work today only because MATLAB's linspace()
%   lands exactly on 0 for a range symmetric about 0 with an ODD point
%   count - change either the range, the point count (e.g. to an even
%   number, which by construction never samples the midpoint at all), or
%   the target value, and an exact-equality lookup silently returns an
%   EMPTY index instead of erroring loudly, which can then propagate an
%   empty/NaN value through everything downstream with no clear failure
%   point. Caught project-wide in the 2026-09-21 code review (see
%   ASSUMPTIONS.md / docs/THEORY_AND_CODE_GUIDE.md). Never returns empty
%   for a non-empty vec.
[~, idx] = min(abs(vec - val));
end
