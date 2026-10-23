function [scrubRadius, casterTrail, groundPt] = computeScrubCasterTrail(LBJ, kingpinDirUp, contactPatch, side)
%COMPUTESCRUBCASTERTRAIL Scrub radius (front view) and mechanical caster
%   trail (side view) from the kingpin-axis/ground intersection vs the tyre
%   contact patch. kingpinDirUp must point "upward" (see computeCasterKPI).
%
%   scrubRadius > 0 : the kingpin axis meets the ground INBOARD of the
%                     contact-patch centre (conventional positive scrub).
%   casterTrail > 0 : the contact patch is BEHIND the kingpin ground point
%                     (conventional positive mechanical trail; X rearward).
%   side : 'L' (default) or 'R' - the corner's hp.side.
%
%   SIGN FIX (2026-09-24 solver code review, finding S2): scrub used to be
%   groundPt(2) - contactPatch(2) with no side argument, so the shipped
%   front-left corner (kingpin ground point 47 mm inboard of the contact
%   patch - positive scrub) read -47.4 mm. Trail was already correct.
%
%   The ground plane is taken as the horizontal (chassis-frame) plane
%   through contactPatch - pass contactPatch(3) = wheelCentre_z - tyre
%   radius so it moves with wheel travel (runCornerSweep.m does).
if nargin < 4 || isempty(side)
    side = 'L';
end
switch upper(side(1))
    case 'L', s = 1;
    case 'R', s = -1;
    otherwise
        error('computeScrubCasterTrail:badSide', 'side must be ''L'' or ''R'' (got ''%s'').', side);
end
if abs(kingpinDirUp(3)) < 1e-9
    scrubRadius = NaN; casterTrail = NaN; groundPt = [NaN NaN NaN];
    return;
end
t = (contactPatch(3) - LBJ(3)) / kingpinDirUp(3);   % kingpin axis meets the ground plane
groundPt = LBJ + t * kingpinDirUp;
scrubRadius = -s * (groundPt(2) - contactPatch(2));
casterTrail = contactPatch(1) - groundPt(1);
end
