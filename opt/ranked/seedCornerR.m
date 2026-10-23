function c = seedCornerR(rp, axle)
%SEEDCORNERR Starting corner for the ranked optimizer, built only from the
% vehicle parameters and generic FSAE proportions (no previous design), so
% the answer is not anchored to any earlier hardpoint set. Left corner.
isFront = strcmp(axle, 'front');
if isFront
    wc = [0, rp.trackFront/2, rp.tyreRadius];
    camber = rp.staticCamber(1);
else
    wc = [rp.wheelbase, rp.trackRear/2, rp.tyreRadius];
    camber = rp.staticCamber(2);
end
y = rp.chassisHalfWidth + mean(rp.pickupStandoff);
c.axle = axle;
c.wheel = struct('center', wc, 'spin', [0, cosd(camber), -sind(camber)], ...
    'radius', rp.tyreRadius, 'width', rp.tyreWidth, 'rimRadius', rp.rimRadius);
c.upper = arm(wc + [0 -45 95], wc(1), y, 270, mean(rp.apexAngleRange));
c.lower = arm(wc + [0 -35 -95], wc(1), y, 110, mean(rp.apexAngleRange));
if isFront
    xi = 70; if getfield_or(rp, 'rackAheadOfFrontHoop', true), xi = min(xi, rp.frontHoopX - 60); end   % the rack ahead of the front hoop
    c.tie = struct('outer', wc + [70 -55 10], 'inner', [xi, y - 40, wc(3) + 10]);
else
    c.tie = struct('outer', wc + [70 -45 -60], 'inner', [wc(1) + 70, y, wc(3) - 60]);
end
end

function a = arm(bj, x, y, z, apex)
half = (bj(2) - y) * tand(apex/2);
a = struct('bj', bj, 'mf', [x - half, y, z], 'mr', [x + half, y, z]);
end
