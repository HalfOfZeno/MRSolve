function summary = computeChassisPackaging(hpF, hpR, vp)
%COMPUTECHASSISPACKAGING First-pass screen: does any FIXED (chassis-side)
%   suspension hardpoint fall inside the FSAE Rules 2027 V1.0 Side Impact
%   Structure keep-out zone? This is a NEW-CHASSIS-DESIGN tool: it exists
%   to catch a suspension/chassis layout collision EARLY, before the two
%   sub-teams lock their designs independently.
%
%   The zone's HEIGHT is the whole side structure, from the bottom of the
%   Lower Side Impact member / floor up to 345 mm above it (REAL rule
%   numbers, placeholder datum vp.chassisLowerSISHeightMm):
%     tube frame: F.6.4.5 Lower SI member (bottom of the Main and Front
%                 Hoops), F.6.4.4.b Upper SI member top edge 290-345 mm
%                 above the lowest point of the Lower member, F.6.4.6 the
%                 Diagonal member triangulating the bays between them --
%                 so tubes occupy [lower member, lower + up to 345 mm]
%     monocoque:  F.7.5.1 Side Impact Zone >= 290 mm tall from the floor,
%                 F.7.5.3 the part from the floor to 345 mm above it must
%                 have 2-tube equivalence and NO openings in side view
%   CHANGED 2026-09-24 (independent review R1-S4): only the 290-345 mm band
%   (where the Upper member's top edge sits) used to be screened, which
%   misses the Lower and Diagonal members and the monocoque's solid wall.
%   Its LONGITUDINAL extent (Front Hoop X to Main Hoop X) and its LATERAL
%   half-width are PLACEHOLDER (vp.chassisFrontHoopX / vp.chassisMainHoopX /
%   vp.chassisSideHalfWidth, ASSUMED-CHASSIS-1/2/3 - see
%   config/vehicleParams.m) because no chassis CAD exists yet for this new
%   chassis - exactly what this tool is being used to help design.
%
%   This is NOT a rules-compliance check (it genuinely can't be, without
%   knowing where the tubes actually go - see metrics/checkRulesGate.m for
%   the rules this tool CAN gate on) - it is an early-warning screen: "this
%   suspension pickup point would need the side structure to route AROUND
%   it", worth knowing before a physical collision gets discovered in CAD
%   assembly, or worse, in the shop.
%
%   The zone is a box between the hoops, from the centreline out to
%   vp.chassisSideHalfWidth; each point inside it is also labelled by
%   zonePart: 'side structure' (the outer vp.chassisSideWallDepthMm, where
%   the SIS members / monocoque side run) or 'inboard of side structure
%   (cockpit)'. Either way the chassis would have to route around it.
%
%   Checks only FIXED (chassis-mounted) points - BOTH inboard pivots of
%   each wishbone (core/wishboneLegPoints.m), tie-rod inner, bellcrank pivot, damper chassis mount -
%   not the moving linkage envelope vs the TYRE, which is already covered
%   separately by metrics/computePackagingClearance.m.
%
%   Also treats the chassis-structure height band as measured from the
%   same Z=0 ground plane used everywhere else in this project (this tool
%   has no separate floor/ground-offset model for the chassis specifically)
%   - a simplification worth revisiting once a real floor line exists.
%
%   Returns summary with fields:
%     points          - struct array, one row per checked hardpoint, with
%                        name, xyz, insideZone, clearanceMm (negative if
%                        inside the zone, i.e. "this deep past the nearest
%                        face"; positive if outside, i.e. "this far clear")
%     anyInsideZone   - true if ANY checked point falls inside the zone
%     worstClearanceMm - the minimum (worst-case) clearanceMm across all
%                        points
%     worstPointName  - which point that worst case belongs to
% Datum: the lowest point of the Lower Side Impact member / floor sits
% vp.chassisLowerSISHeightMm above ground (placeholder; V.1.4.2: <= 90 mm,
% should be <= 75 mm -- checked in metrics/checkFSAERulesCompliance.m).
% The 345 mm top is the most the Upper member's top edge may sit above it
% (F.6.4.4.b) and the monocoque's no-opening height (F.7.5.3).
if isfield(vp, 'chassisLowerSISHeightMm') && ~isempty(vp.chassisLowerSISHeightMm)
    zLSIS = vp.chassisLowerSISHeightMm;
else
    zLSIS = 0;
end
zLo = zLSIS; zHi = zLSIS + 345;         % mm, REAL rule offsets, placeholder datum
xLo = vp.chassisFrontHoopX;
xHi = vp.chassisMainHoopX;
yHalf = vp.chassisSideHalfWidth;
wallDepth = 40;                                   % mm, default tube OD + clearance
if isfield(vp, 'chassisSideWallDepthMm') && ~isempty(vp.chassisSideWallDepthMm)
    wallDepth = vp.chassisSideWallDepthMm;
end

pointsF = chassisSidePoints(hpF);
pointsR = chassisSidePoints(hpR);
allPts = [pointsF, pointsR];

report = struct('name', {}, 'point', {}, 'insideZone', {}, 'zonePart', {}, 'clearanceMm', {});
for k = 1:numel(allPts)
    p = allPts(k).xyz;
    insideX = p(1) >= xLo && p(1) <= xHi;
    insideZ = p(3) >= zLo && p(3) <= zHi;
    insideY = abs(p(2)) <= yHalf;
    inside = insideX && insideZ && insideY;
    % which part of the zone: the side-structure WALL (outermost
    % vp.chassisSideWallDepthMm of the half-width, where the SIS tubes /
    % monocoque side run) or the cockpit inboard of it (review R2-S4)
    if inside
        if abs(p(2)) >= yHalf - wallDepth
            where = 'side structure';
        else
            where = 'inboard of side structure (cockpit)';
        end
    else
        where = '';
    end

    if inside
        % Distance to the NEAREST face of the box, reported negative (this
        % far past that face, into the keep-out zone).
        distToFaces = [p(1)-xLo, xHi-p(1), p(3)-zLo, zHi-p(3), yHalf-abs(p(2))];
        clearance = -min(distToFaces);
    else
        dX = max([xLo - p(1), p(1) - xHi, 0]);
        dY = max(abs(p(2)) - yHalf, 0);
        dZ = max([zLo - p(3), p(3) - zHi, 0]);
        clearance = sqrt(dX^2 + dY^2 + dZ^2);
    end

    row.name = allPts(k).name;
    row.point = p;
    row.insideZone = inside;
    row.zonePart = where;
    row.clearanceMm = clearance;
    report(end+1) = row; %#ok<AGROW>
end

summary = struct();
summary.points = report;
summary.anyInsideZone = any([report.insideZone]);
[worstVal, worstIdx] = min([report.clearanceMm]);
summary.worstClearanceMm = worstVal;
summary.worstPointName = report(worstIdx).name;
summary.bandZ = [zLo zHi];   % mm above ground, for reporting/tests
end

function pts = chassisSidePoints(hp)
% Only the FIXED/chassis-side points - inboard pivots, tie-rod inner,
% bellcrank, damper chassis mount - not the moving ball joints/wheel.
label = @(s) [hp.corner ' ' s];
pts = struct('name', {}, 'xyz', {});
Pu = wishboneLegPoints(hp.upper);   % both chassis pivots of each arm (review R2-S4)
Pl = wishboneLegPoints(hp.lower);
pts(end+1) = struct('name', label('upper wishbone inboard (front leg)'), 'xyz', Pu(1,:));
pts(end+1) = struct('name', label('upper wishbone inboard (rear leg)'),  'xyz', Pu(2,:));
pts(end+1) = struct('name', label('lower wishbone inboard (front leg)'), 'xyz', Pl(1,:));
pts(end+1) = struct('name', label('lower wishbone inboard (rear leg)'),  'xyz', Pl(2,:));
pts(end+1) = struct('name', label('tie-rod inner'), 'xyz', hp.tie.inner0);
if isfield(hp, 'bellcrank')
    pts(end+1) = struct('name', label('bellcrank pivot'), 'xyz', hp.bellcrank.pivot);
end
if isfield(hp, 'damper')
    pts(end+1) = struct('name', label('damper chassis mount'), 'xyz', hp.damper.chassisPoint);
end
end
