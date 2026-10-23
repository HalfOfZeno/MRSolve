function report = computePackagingClearance(hp, grid, travelWindowMm)
%COMPUTEPACKAGINGCLEARANCE Worst-case clearance between the moving linkage
%   (wishbone legs, tie-rod, pushrod, bellcrank arms, damper) and the
%   wheel/tyre's swept envelope, scanned across an ENTIRE steer x bump grid
%   (see core/runSteerBumpGrid.m) - not just at ride height, because the
%   tightest clearance is usually at a COMBINED extreme (full steer AND
%   near-full bump/droop together), which a single static check would miss.
%
%   The wheel/tyre envelope is approximated as a cylinder: axis = spin
%   axis, radius = hp.wheel.staticRadius, half-length = hp.wheel.width/2.
%   Each link is approximated as a zero-thickness line segment, sampled at
%   several points along its length. This is a first-pass geometric screen,
%   not a CAD collision check - a reported clearance of, say, 15mm means
%   "15mm between the LINK CENTRELINE and the tyre surface", so subtract
%   your actual rod-end/tube diameter (plus a safety margin) before judging
%   whether it's actually safe.
%
%   Also reports the lowest Z reached by any linkage point across the grid
%   (a ground-strike risk proxy for the suspension hardware itself - this
%   tool does not model the floor/splitter/underbody, so it is NOT a full
%   dynamic-ground-clearance check). Heights are measured from the ground,
%   which moves with wheel travel (wheelCentre_z - tyre radius in the
%   chassis frame, heave assumed).
%
%   travelWindowMm (optional, [droop bump] in mm, e.g. the stroke-limited
%   usable travel from computeShockStrokeUsage.m): grid cells whose wheel
%   travel lies outside it are skipped - the demo grid's +-25 deg thetaL
%   reaches ~+-130 mm of travel, far past where the damper bottoms out, and
%   ground clearance at a travel the car can never reach is meaningless.
%   report.nCellsChecked says how many cells were actually used.
if nargin < 3 || isempty(travelWindowMm)
    travelWindowMm = [-Inf Inf];
end
nT = size(grid.pose, 1); nR = size(grid.pose, 2);
d = deriveCornerGeometry(hp);     % link lengths, for the bellcrank solve

report = struct();
report.minClearanceMm = Inf;
report.minClearanceLink = '';
report.minClearanceThetaL = NaN;
report.minClearanceRack = NaN;
report.lowestZ = Inf;
report.lowestZThetaL = NaN;
report.lowestZRack = NaN;
report.nCellsChecked = 0;
% per-cell results (SUITE, 28 Sep 2026: for viz/app/vizClearanceHeatmap.m -
% a single worst number hides WHERE the tight spot is); NaN = not checked
report.clearanceGrid = nan(nT, nR);
report.linkGrid = cell(nT, nR);
report.travelGrid = nan(nT, nR);
report.thetaL = grid.thetaL; report.rack = grid.rack;

for i = 1:nT
    for j = 1:nR
        if ~grid.converged(i, j)
            continue;
        end
        travel = grid.pose{i, j}.wheelCenter(3) - hp.wheel.center0(3);
        report.travelGrid(i, j) = travel;
        if travel < travelWindowMm(1) || travel > travelWindowMm(2)
            continue;
        end
        report.nCellsChecked = report.nCellsChecked + 1;
        pose = grid.pose{i, j};
        thBc = NaN;
        if isfield(grid, 'thetaBc'), thBc = grid.thetaBc(i, j); end
        segs = linkSegments(hp, pose, d, thBc);
        cellMin = Inf; cellLink = '';

        for k = 1:numel(segs)
            pts = samplePointsOnSegment(segs(k).a, segs(k).b, 6);
            for p = 1:size(pts, 1)
                c = pointToCylinderClearance(pts(p,:), pose.wheelCenter, pose.spinAxis, ...
                    hp.wheel.staticRadius, hp.wheel.width/2, hp.wheel.rimRadius);
                if c < cellMin, cellMin = c; cellLink = segs(k).name; end
                if c < report.minClearanceMm
                    report.minClearanceMm = c;
                    report.minClearanceLink = segs(k).name;
                    report.minClearanceThetaL = grid.thetaL(i);
                    report.minClearanceRack = grid.rack(j);
                end
                % height above the GROUND, which moves with travel
                % (wheelCentre_z - R in the chassis frame) - fixed
                % 2026-09-24, finding S4: it used to be chassis Z, which
                % flagged full DROOP as the ground-strike case
                zAboveGround = pts(p,3) - (pose.wheelCenter(3) - hp.wheel.staticRadius);
                if zAboveGround < report.lowestZ
                    report.lowestZ = zAboveGround;
                    report.lowestZThetaL = grid.thetaL(i);
                    report.lowestZRack = grid.rack(j);
                end
            end
        end
        report.clearanceGrid(i, j) = cellMin;
        report.linkGrid{i, j} = cellLink;
    end
end
end

function segs = linkSegments(hp, pose, d, thBc)
% every moving link as a centreline segment. CHANGED 2026-09-24
% (independent review R1-S8): wishbone legs come from core/
% wishboneLegPoints.m (real pivots where the hardpoint file has them, else
% spread along the pivot axis), and the pushrod, bellcrank arms and damper
% are now checked as full segments at the solved bellcrank angle (they used
% to be the pushrod's outboard point only, bellcrank/damper not at all).
segs = struct('name', {}, 'a', {}, 'b', {});
Pu = wishboneLegPoints(hp.upper);
Pl = wishboneLegPoints(hp.lower);
for k = 1:2
    segs(end+1) = struct('name', 'upper wishbone', 'a', Pu(k,:), 'b', pose.UBJ); %#ok<AGROW>
    segs(end+1) = struct('name', 'lower wishbone', 'a', Pl(k,:), 'b', pose.LBJ); %#ok<AGROW>
end
% inner end at the ACTUAL (rack-displaced) point
segs(end+1) = struct('name', 'tie-rod/toe-link', 'a', pose.TRI, 'b', pose.TRO);

if isfield(hp, 'pushrod')
    pin = getPushrodInboardPoint(hp, pose);           % pushrod end on the arm/upright
    if isnan(thBc)                                    % not continued by the grid: solve fresh
        [thBc, ~, convBc] = solveBellcrank(hp, d, pin, []);
    else
        convBc = true;
    end
    if convBc
        bc = hp.bellcrank;
        pArm = rotatePointAboutAxis(bc.pushrodArmPoint0, bc.pivot, bc.axisDir, thBc);
        dArm = rotatePointAboutAxis(bc.damperArmPoint0,  bc.pivot, bc.axisDir, thBc);
        segs(end+1) = struct('name', 'pushrod',             'a', pin,      'b', pArm);
        segs(end+1) = struct('name', 'bellcrank (pushrod arm)', 'a', bc.pivot, 'b', pArm);
        segs(end+1) = struct('name', 'bellcrank (damper arm)',  'a', bc.pivot, 'b', dArm);
        if isfield(hp, 'damper')
            segs(end+1) = struct('name', 'damper', 'a', dArm, 'b', hp.damper.chassisPoint);
        end
    else
        segs(end+1) = struct('name', 'pushrod (outboard end; bellcrank not solved)', 'a', pin, 'b', pin);
    end
end
end

function pts = samplePointsOnSegment(a, b, n)
t = linspace(0, 1, n)';
pts = a + t .* (b - a);
end
