function [hpF, hpR] = mr001Seed(car)
%MR001SEED Generic seed hardpoints for the MR001 iteration - NOT a design.
%
%   [hpF, hpR] = mr001Seed(car)
%
% Builds a left-front and a left-rear corner from the car's INPUTS alone
% (wheelbase, tracks, wheel radius / width / rim, chassis envelope, damper
% length, static camber) using the ranked optimizer's own generic seed
% (opt/ranked/seedCornerR.m: wishbones at generic FSAE proportions, apex
% angle mid-range) and its generic pushrod / rocker / damper start
% (rankedActuationVariables.m). No coordinate from any earlier hardpoint
% set (v6, "fresh", placeholders) enters: the template struct is created
% here, empty, and only the fields cornerToHp fills exist.
%
% The point of the seed is that MR001 assembles and every solver runs from
% day one, so the inputs can be confirmed one by one against a working
% car; the geometry itself is produced later by optimizeCorner (ranked,
% seed 'generic') / optimizeEverything once the inputs are confirmed
% (mr001Status lists what is still open). Compliance is zero in the
% template: with car.structure.compliance.model = 'derived' the solvers
% take it from the link stiffnesses instead (structure/linkCompliance.m).

rpF = rankedParams(car, 'front'); rpR = rankedParams(car, 'rear');   % the rear frame side may be wider (engine bay)
% the wheel centres come from the geometry INPUTS, not from any hardpoints
rpF = inputs(rpF, car); rpR = inputs(rpR, car);

hpF = oneCorner('front', rpF, car.setup.staticCamberFront_deg);
hpR = oneCorner('rear',  rpR, car.setup.staticCamberRear_deg);
% rear: the differential output (half-shaft inboard joint) is a packaging
% INPUT the team confirms (chain-driven diff on the chassis, ahead of the
% axle line, below the wheel centre); generic start until then
wc = hpR.wheel.center0;
hpR.driveshaft = struct('inboardPoint', [wc(1) - 30, 60, wc(3) - 100]);
end

function rp = inputs(rp, car)
rp.wheelbase  = car.geometry.wheelbase_m  * 1000;
rp.trackFront = car.geometry.trackFront_m * 1000;
rp.trackRear  = car.geometry.trackRear_m  * 1000;
rp.tyreRadius = car.geometry.wheelRadius_m * 1000;
rp.tyreWidth  = car.geometry.tireSectionWidth_m * 1000;
rp.rimRadius  = car.geometry.rimRadius_m * 1000;
end

function hp = oneCorner(axle, rp, camber)
c = seedCornerR(rp, axle);
[x, ~, ~, unpack] = rankedActuationVariables(c, rp);   % adds the generic rocker / pushrod / damper
c = unpack(x);
t = struct('side', 'L', 'corner', axle, 'upper', struct(), 'lower', struct(), 'tie', struct(), ...
    'wheel', struct('center0', c.wheel.center(:)', 'staticRadius', rp.tyreRadius, 'width', rp.tyreWidth, ...
                    'staticCamber0', camber, 'rimRadius', rp.rimRadius), ...
    'pushrod', struct(), 'bellcrank', struct(), 'damper', struct(), ...
    'compliance', struct('toePerFy', 0, 'camberPerFy', 0, 'toePerMz', 0));
hp = cornerToHp(c, t);
end
