function cI = cockpitIntrusionR(p, rp)
%COCKPITINTRUSIONR Depth (mm) of points p (Nx3) inside the cockpit side
% structure zone: between the Front and Main Hoops, inside the frame and
% within the side impact structure height (F.6.4.4, F.7.5.1). Negative
% values are clearances outside the zone.
dx = min(p(:,1) - rp.frontHoopX, rp.mainHoopX - p(:,1));
dy = rp.chassisHalfWidth - abs(p(:,2));
dz = min(p(:,3) - rp.sisFloorHeight, rp.sisFloorHeight + rp.sisHeight - p(:,3));
cI = min([dx, dy, dz], [], 2);
end
