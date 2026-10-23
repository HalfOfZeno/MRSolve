function [casterDeg, kpiDeg, kingpinDirUp] = computeCasterKPI(kingpinDir, side)
%COMPUTECASTERKPI Caster (side-view kingpin inclination) and KPI (front-view
%   kingpin inclination) from the kingpin axis direction.
%
%   casterDeg > 0 : top of the kingpin axis is rearward of the bottom
%                   (conventional positive caster; X is rearward here).
%   kpiDeg    > 0 : top of the kingpin axis is INBOARD of the bottom
%                   (conventional positive KPI / steering-axis inclination).
%   side : 'L' (default) or 'R' - the corner's hp.side.
%
%   SIGN FIX (2026-09-24 solver code review, finding S2): KPI used to be
%   atand(d_y/d_z) with no side argument, so a normal top-inboard kingpin
%   on the left corner read NEGATIVE (-6.0 deg on the shipped front
%   hardpoints). Caster was already correct on both sides and is unchanged.
if nargin < 2 || isempty(side)
    side = 'L';
end
switch upper(side(1))
    case 'L', s = 1;
    case 'R', s = -1;
    otherwise
        error('computeCasterKPI:badSide', 'side must be ''L'' or ''R'' (got ''%s'').', side);
end
d = kingpinDir(:)' / norm(kingpinDir);
if d(3) < 0
    d = -d;   % ensure "upward" for a consistent sign convention
end
kpiDeg    = -s * atand(d(2) / d(3));
casterDeg = atand(d(1) / d(3));
kingpinDirUp = d;
end
