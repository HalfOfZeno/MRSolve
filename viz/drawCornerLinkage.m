function drawCornerLinkage(ax, hp, pose, thetaBc, pal)
%DRAWCORNERLINKAGE Draw one corner's wishbones, kingpin/upright, tie-rod,
%   wheel/tyre, and (if present) pushrod/bellcrank/damper into an existing
%   axes - the geometry-only inner routine shared by viz/plotAssembly3D.m
%   (one corner, its own ground plane/legend/lighting) and
%   viz/plotCarAssembly3D.m (up to four corners sharing ONE ground
%   plane/legend/lighting so the car reads as a single scene, not four
%   independent plots pasted together).
%
%   Pass thetaBc = [] to skip the pushrod/bellcrank/damper (e.g. a corner
%   with no actuation hardpoints defined, or a step where the bellcrank
%   solve is not meaningful).
jointR = 9;   % ball-joint sphere radius, mm (cosmetic)
pivotR = 6;   % fixed-pivot sphere radius, mm (cosmetic)

%% ---- Wishbones -------------------------------------------------------------
Pu = wishboneLegPoints(hp.upper);   % real pivots where given (R1-S8)
for k = 1:2
    plot3(ax, [Pu(k,1) pose.UBJ(1)], [Pu(k,2) pose.UBJ(2)], [Pu(k,3) pose.UBJ(3)], ...
        '-', 'Color', pal.upperWishbone, 'LineWidth', 2.5, 'HandleVisibility', 'off');
    drawSphereMarker(ax, Pu(k,:), pivotR, pal.upperWishbone);
end
Pl = wishboneLegPoints(hp.lower);
for k = 1:2
    plot3(ax, [Pl(k,1) pose.LBJ(1)], [Pl(k,2) pose.LBJ(2)], [Pl(k,3) pose.LBJ(3)], ...
        '-', 'Color', pal.lowerWishbone, 'LineWidth', 2.5, 'HandleVisibility', 'off');
    drawSphereMarker(ax, Pl(k,:), pivotR, pal.lowerWishbone);
end

%% ---- Kingpin (upright) + tie-rod / toe-link -------------------------------
plot3(ax, [pose.UBJ(1) pose.LBJ(1)], [pose.UBJ(2) pose.LBJ(2)], [pose.UBJ(3) pose.LBJ(3)], ...
    '-', 'Color', pal.upright, 'LineWidth', 2, 'HandleVisibility', 'off');
drawSphereMarker(ax, pose.UBJ, jointR, pal.upright);
drawSphereMarker(ax, pose.LBJ, jointR, pal.upright);

plot3(ax, [pose.TRI(1) pose.TRO(1)], [pose.TRI(2) pose.TRO(2)], [pose.TRI(3) pose.TRO(3)], ...
    '-', 'Color', pal.tieRod, 'LineWidth', 2, 'HandleVisibility', 'off');
drawSphereMarker(ax, pose.TRO, jointR, pal.tieRod);
drawSphereMarker(ax, pose.TRI, pivotR, pal.tieRod);    % rack-displaced inner point

%% ---- Wheel / tyre ----------------------------------------------------------
n = pose.spinAxis(:)' / norm(pose.spinAxis);
R = hp.wheel.staticRadius;
halfW = hp.wheel.width / 2;
drawTireCylinder(ax, pose.wheelCenter, n, R, halfW, pal.tire, 0.92);

theta = linspace(0, 2*pi, 48)';
tmp = [1 0 0]; if abs(dot(tmp, n)) > 0.9, tmp = [0 0 1]; end
e1 = cross(n, tmp); e1 = e1 / norm(e1);
e2 = cross(n, e1);
for side = [-1 1]
    faceCentre = pose.wheelCenter + side*halfW*n;
    circ = faceCentre + R * (cos(theta) * e1 + sin(theta) * e2);
    plot3(ax, circ(:,1), circ(:,2), circ(:,3), '-', 'Color', pal.rim, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
drawSphereMarker(ax, pose.wheelCenter, 10, pal.rim);

contactPatch = pose.wheelCenter; contactPatch(3) = pose.wheelCenter(3) - hp.wheel.staticRadius;   % moving ground
plot3(ax, contactPatch(1), contactPatch(2), contactPatch(3), 'x', ...
    'Color', pal.contactPatch, 'LineWidth', 2.5, 'MarkerSize', 11, 'HandleVisibility', 'off');

%% ---- Pushrod / bellcrank / damper ------------------------------------------
if isfield(hp, 'pushrod') && ~isempty(thetaBc)
    pin = getPushrodInboardPoint(hp, pose);
    bcArm = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
    damArm = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);

    plot3(ax, [pin(1) bcArm(1)], [pin(2) bcArm(2)], [pin(3) bcArm(3)], '-', ...
        'Color', pal.pushrod, 'LineWidth', 2.2, 'HandleVisibility', 'off');
    drawSphereMarker(ax, pin, pivotR, pal.pushrod);

    plot3(ax, [hp.bellcrank.pivot(1) bcArm(1)], [hp.bellcrank.pivot(2) bcArm(2)], [hp.bellcrank.pivot(3) bcArm(3)], ...
        '-', 'Color', pal.bellcrank, 'LineWidth', 2.2, 'HandleVisibility', 'off');
    plot3(ax, [hp.bellcrank.pivot(1) damArm(1)], [hp.bellcrank.pivot(2) damArm(2)], [hp.bellcrank.pivot(3) damArm(3)], ...
        '-', 'Color', pal.bellcrank, 'LineWidth', 2.2, 'HandleVisibility', 'off');
    drawSphereMarker(ax, hp.bellcrank.pivot, pivotR+1, pal.bellcrank);
    drawSphereMarker(ax, bcArm, pivotR, pal.bellcrank);

    plot3(ax, [damArm(1) hp.damper.chassisPoint(1)], [damArm(2) hp.damper.chassisPoint(2)], [damArm(3) hp.damper.chassisPoint(3)], ...
        '-', 'Color', pal.damper, 'LineWidth', 2.2, 'HandleVisibility', 'off');
    drawSphereMarker(ax, hp.damper.chassisPoint, pivotR, pal.damper);
end
end
