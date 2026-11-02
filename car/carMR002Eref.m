function car = carMR002Eref()
%CARMR002EREF The MR002E car as built in CAD (2 Nov 2026): MR002 front,
% rev D variant-b rear (leaned Main Hoop, tabs, post X 1720), the CAD mass
% rows (frame, driver in the Percy v2 posture, engine, Drexler diff), frame
% torsional stiffness from the beam model (2302 N m/deg). This is the
% reference every MR003 comparison is made against, and the base layout the
% MR003 frame-station model moves (chassis/frameBaseMR002E.m).
car = carMR002();
root = fileparts(fileparts(mfilename('fullpath')));
D = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_b.mat'));
car.geometry.hpRear = D.hpRear; car.chassis.rearPostX_mm = 1720; car.chassis.mainHoopX_mm = 1238.9;
car.chassis.mainHoopLean_deg = 8.5;
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
B = frameBaseMR002E(); C = car.mass.components;
for k = 1:size(B.cadRows, 1)
    i = find(strncmpi({C.name}, B.cadRows{k, 1}, numel(B.cadRows{k, 1})), 1);
    C(i).mass_kg = B.cadRows{k, 2}; C(i).x_mm = B.cadRows{k, 3}; C(i).z_mm = B.cadRows{k, 4}; C(i).tag = 'CAD';
end
car.mass.components = C; car.mass.driver_kg = 75;
if isfield(car.mass, 'fromComponents'), car.mass = rmfield(car.mass, 'fromComponents'); end
car.mass.useComponents = true;
car.chassis.torsionalStiffness_NmPerDeg = B.frame.K;
car.meta.name = 'MR002E'; car.meta.hardpointSet = 'MR002 front + rev D (b) rear, CAD masses';
car = carRederiveTotals(car);
end
