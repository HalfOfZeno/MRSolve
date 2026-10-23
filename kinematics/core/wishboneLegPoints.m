function P = wishboneLegPoints(arm)
%WISHBONELEGPOINTS The two inboard (chassis) pivot points of a wishbone,
%   as a 2x3 matrix [front leg; rear leg].
%   Uses arm.legPoints when the hardpoint file gives both real pivots;
%   otherwise places them arm.legSpread apart ALONG THE PIVOT AXIS
%   (arm.axisDir), centred on arm.axisPoint.
%   Added 2026-09-24 (independent review R1-S8): the packaging screen and
%   the drawing used to centre the legs on axisPoint along global X, which
%   put the rear lower wishbone's legs 150 mm forward of where they are
%   (its axisPoint is the FRONT pivot).
if isfield(arm, 'legPoints') && ~isempty(arm.legPoints)
    P = arm.legPoints;
    return
end
u = arm.axisDir(:)' / norm(arm.axisDir);
P = [arm.axisPoint - 0.5 * arm.legSpread * u; arm.axisPoint + 0.5 * arm.legSpread * u];
end
