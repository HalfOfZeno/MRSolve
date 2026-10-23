function L = layoutEnvelope(car)
%LAYOUTENVELOPE Where each component is ALLOWED to sit (24 Oct 2026) - the
% packaging boxes the mass-layout optimizer (mass/optimizeMassLayout.m)
% moves components inside. Car frame: X rearward from the front axle, Z up
% from the ground (mm). Boxes come from the chassis envelope in car.chassis
% (front hoop / main hoop X, PLACEHOLDER until chassis CAD) and FSAE 2027
% rules; a component not listed is FIXED where the mass table has it
% (wheels, driver - the driver is placed by the cockpit template T.1 and the
% 95th-percentile male T.1.6, not by the optimizer).
%
%   L(k).name   matches a row of car.mass.components (case-insensitive prefix)
%   L(k).x / L(k).z   [lo hi] mm, L(k).y  fixed or [lo hi]
%   L(k).why    the rule / packaging reason for the box
fh = car.chassis.frontHoopX_mm; mh = car.chassis.mainHoopX_mm; wb = car.geometry.wheelbase_m * 1000;
sis = car.chassis.lowerSISHeight_mm;
L = struct('name', {}, 'x', {}, 'y', {}, 'z', {}, 'why', {});
add = @(n, x, y, z, w) struct('name', n, 'x', x, 'y', y, 'z', z, 'why', w);
% engine: behind the main hoop (firewall T.1.8), ahead of the rear axle by the
% chain centre, sump above V.1.4.1 ground clearance; crank height is the lever
L(end+1) = add('Engine + gearbox', [min(mh + 100, wb - 300), wb - 120], 0, [230 300], ...
    'aft of main hoop / firewall (T.1.8.4), chain centre to the axle, sump >= 30 mm ground clearance (V.1.4.1)');
L(end+1) = add('Fuel + tank', [mh - 150, mh + 350], 0, [150 260], ...
    'inside the primary structure, not in the cockpit (T.1.8.2), low for CG; between the seat back and the engine');
L(end+1) = add('Radiator + cooling', [mh - 400, mh + 400], [250 420], [200 400], ...
    'sidepod, either side; T.7.6.2 inboard of the tyre tangent line');
L(end+1) = add('Electrics + battery', [mh - 500, wb + 100], [-420 420], [120 350], ...
    'anywhere in the frame; the one free lump the optimizer uses to trim balance');
L(end+1) = add('Exhaust', [mh + 100, wb + 150], 0, [200 450], 'rear of the car, below the muffler height limit (IC.6)');
L(end+1) = add('Differential, sprockets, mounts', [wb - 80, wb + 80], 0, [200 260], 'on the rear axle line');
L(end+1) = add('Suspension links, rockers, dampers', [fh - 100, wb + 50], 0, [180 420], ...
    'rocker / damper packaging: inboard dampers can sit low (behind the front bulkhead) or high (on the hoops)');
L(end+1) = add('Brake hydraulics, pedal box', [fh + 150, fh + 450], 0, [120 260], 'pedal box ahead of the front hoop, 25 mm from the AIP (F.8.6.3)');
L(end+1) = add('Undertray, sidepods, bodywork', [100, wb - 100], 0, [60 150], 'floor height follows ride height');
L(end+1) = add('Front wing', [-350, -200], 0, [100 220], 'T.7.5.a <= 700 mm ahead of the front tyres, T.7.7.1.c <= 250 mm outboard');
L(end+1) = add('Rear wing', [wb - 200, wb + 230], 0, [650 1100], 'rear aero zone (T.7.3.3), T.7.5.b <= 250 mm behind the rear tyres, T.7.7.1.a <= 1200 mm');
L(end+1) = add('Chassis frame', [650 900], 0, [250 290], 'the frame CG follows the hoops; small freedom');
L(end+1) = add('Seat, pedals, controls', [550 750], 0, [180 240], 'cockpit items follow the driver');
L(end+1) = add('Misc', [400 1300], 0, [150 280], 'looms / fasteners / ballast - ballast is the last balance trim');
end
