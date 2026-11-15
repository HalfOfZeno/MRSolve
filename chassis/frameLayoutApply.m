function car = frameLayoutApply(car, B, S, opts)
%FRAMELAYOUTAPPLY Put the MR003 stations (chassis/frameStations.m) into a car
% whose component table is the MR002E CAD layout (car/carMR002Eref.m): the
% blocks move with their station, the frame row gains / loses tube mass with
% its bay lengths, the torsional stiffness follows the bays, the rear corner
% and the rear wheel rows follow the wheelbase.
%
%   car = frameLayoutApply(carRef, B, S)
%   opts.frameMass_kg frame row mass from the beam FE (structure/frameTorsionFE:
%                     the CAD row x FE tube mass / FE tube mass of the base) - used
%                     by optimizeFrameLayout; without it:
%   opts.kgPerM       tube mass per metre of bay length change (default 6:
%                     ~7 longitudinal members per bay pair, 25.4 x 1.24-1.6 at
%                     0.74-0.94 kg/m; ASSUMED, replace with the CAD weldment)
%   opts.bayShare     torsional compliance share [front cockpit rear] of the
%                     MR002E frame (default [0.25 0.45 0.30]; ASSUMED - the open
%                     cockpit bay is the soft one, Milliken ch. 20)
% Moves (relative to the MR002E reference positions):
%   cockpit  (+dxD): Driver; Seat, pedals, controls; Brake hydraulics
%   engine   (+dxD+gE): Engine + gearbox
%   rear     (+dL): Rear wing; Half shafts (to the axle/diff midpoint); wheels
%   diff     x = L + dd
%   spread   Undertray (+(dxD+dL)/2), Suspension links (+dL/2)
%   free     Fuel, Radiator, Electrics, Exhaust, Misc: set by the layout
%            optimizer inside layoutEnvelope (moved here only with their block)
if nargin < 4 || isempty(opts), opts = struct(); end
kgPerM = getfield_or(opts, 'kgPerM', 6); share = getfield_or(opts, 'bayShare', [0.25 0.45 0.30]);
v = S.v; dL = v.L - B.L0;
C = car.mass.components;
idx = @(pre) find(strncmpi({C.name}, pre, numel(pre)), 1);
mv = @(C, pre, dx) setX(C, idx(pre), dx);
C = mv(C, 'Driver', v.dxD); C = mv(C, 'Seat, pedals', v.dxD); C = mv(C, 'Brake hydraulics', v.dxD);
dz = getfield_or(v, 'dzH', 0);
for pre = {'Driver', 'Seat, pedals'}, i = idx(pre{1}); C(i).z_mm = C(i).z_mm + dz; end
C = mv(C, 'Engine + gearbox', v.dxD + v.gE);
C = mv(C, 'Fuel + tank', v.dxD + v.gE / 2); C = mv(C, 'Exhaust', v.dxD + v.gE);
% 16 Nov 2026 (Step 6 part 3): the engine pose - the engine row takes the posed CoM (pitch about the countershaft +
% height), the exhaust rides with the engine height
if isfield(S, 'enginePose')
    i = idx('Engine + gearbox'); e0 = B.engine.com; e1 = S.engine.com;
    C(i).x_mm = C(i).x_mm + (e1(1) - (e0(1) + v.dxD + v.gE)); C(i).z_mm = C(i).z_mm + (e1(3) - e0(3));
    i = idx('Exhaust'); if ~isempty(i), C(i).z_mm = C(i).z_mm + S.enginePose.dz; end
end
C = mv(C, 'Rear wing', dL); C = mv(C, 'Undertray', (v.dxD + dL) / 2); C = mv(C, 'Suspension links', dL / 2);
i = idx('Differential'); C(i).x_mm = S.diff.x; C(i).z_mm = S.diff.z;
i = idx('Half shafts'); C(i).x_mm = v.L + v.dd / 2;
% frame: base shifted with the cockpit, bays stretched
c0 = B.mh.x - B.fh.x; r0 = (B.L0 + B.post.dx) - B.mh.x;
c1 = S.mh.x - S.fh.x; r1 = S.post.x - S.mh.x;
dm = kgPerM * ((c1 - c0) + (r1 - r0)) / 1000;
if isfield(opts, 'frameMass_kg'), dm = opts.frameMass_kg - B.frame.mass; end   % beam-FE tube mass (optimizeFrameLayout)
i = idx('Chassis frame');
m0 = B.frame.mass; x0 = B.frame.cgX + v.dxD + 0.35 * v.dMH + 0.15 * (r1 - r0);   % rear structure (~50 % of the mass) rides on the MH / post
xAdd = (S.mh.x + S.post.x) / 2;
C(i).mass_kg = m0 + dm; C(i).x_mm = (m0 * x0 + dm * xAdd) / (m0 + dm); C(i).z_mm = B.frame.cgZ;
car.mass.components = C;
if isfield(car.mass, 'fromComponents'), car.mass = rmfield(car.mass, 'fromComponents'); end
car.mass.useComponents = true;
% torsional stiffness: bays in series, compliance ~ bay length
K = B.frame.K / (share(1) + share(2) * c1 / c0 + share(3) * r1 / r0);
car.chassis.torsionalStiffness_NmPerDeg = K;
% wheelbase, rear corner, wheels
if abs(dL) > 1e-9
    car.geometry.wheelbase_m = v.L / 1000;
    car.geometry.hpRear = translateCorner(car.geometry.hpRear, dL);
    car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
end
car = mr001PlaceWheels(car);
% stations for the CAD / the box builder
car.chassis.frontHoopX_mm = S.fh.x; car.chassis.mainHoopX_mm = S.mh.x; car.chassis.mainHoopLean_deg = S.mh.lean;
car.chassis.rearPostX_mm = S.post.x; car.chassis.frontBulkheadX_mm = S.bh.x;
car.chassis.stations = rmfield(S, 'mhX');
car.powertrain.driveline.chainCentreTarget_mm = S.chain.C;    % the layout's real sprocket centre distance
if ~getfield_or(opts, 'fast', false)                         % the layout optimizer only needs massProperties
    car = carRederiveTotals(car);
    if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end
end

function C = setX(C, i, dx)
if ~isempty(i), C(i).x_mm = C(i).x_mm + dx; end
end

function hp = translateCorner(hp, dx)
% every point of the corner moves dx in X (directions / unit axes do not)
pts = {'wheel', 'center0'; 'upper', 'ballJoint0'; 'lower', 'ballJoint0'; 'tie', 'outer0'; 'pushrod', 'inboardOnArm'; ...
       'upper', 'axisPoint'; 'lower', 'axisPoint'; 'tie', 'inner0'; 'bellcrank', 'pivot'; 'bellcrank', 'pushrodArmPoint0'; ...
       'bellcrank', 'damperArmPoint0'; 'damper', 'chassisPoint'; 'driveshaft', 'inboardPoint'};
for k = 1:size(pts, 1)
    if isfield(hp, pts{k, 1}) && isfield(hp.(pts{k, 1}), pts{k, 2}), hp.(pts{k, 1}).(pts{k, 2}) = hp.(pts{k, 1}).(pts{k, 2}) + [dx 0 0]; end
end
for w = {'upper', 'lower'}
    if isfield(hp.(w{1}), 'legPoints'), hp.(w{1}).legPoints = hp.(w{1}).legPoints + [dx 0 0]; end
end
end
