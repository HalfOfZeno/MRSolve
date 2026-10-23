function C = massComponents()
%MASSCOMPONENTS The default component mass table of the car (14 Oct 2026):
% every lump of mass with its position in the car frame (mm; X rearward
% from the front-axle line, Y to the LEFT, Z up from the ground at static
% ride), its own inertia about its own CG (kg m^2, about car-parallel
% axes), whether it is sprung, and for the unsprung items the corner.
% mass/massProperties.m turns it into total mass, CG, yaw / roll / pitch
% inertia, unsprung mass and wheel inertia - the numbers car.mass.* used
% to hold as five PLACEHOLDER scalars. The masses and positions here are
% PLACEHOLDER estimates tuned so that the defaults reproduce the team's
% reconciled targets (225 kg car + 75 kg driver, 45 % front, 260 mm CG):
% replace them row by row with the CAD mass properties (tag them REAL).
% The driver row's mass follows car.mass.driver_kg (carRederiveTotals).
%
%   C = massComponents()      struct array with fields name, mass_kg,
%       x_mm, y_mm, z_mm, Ixx_kgm2, Iyy_kgm2, Izz_kgm2, sprung, corner, tag
rows = {
 % name                                               kg    x     y     z    Ixx   Iyy   Izz   sprung corner tag
 'Chassis frame (steel spaceframe)',                   32,  800,    0,  260,  6.0,  12.0,  8.0,  true,  '',   'PLACEHOLDER'
 'Engine + gearbox (CBR600RR, dry)',                   58, 1050,    0,  260,  3.0,   4.0,  2.5,  true,  '',   'PLACEHOLDER'
 'Driver',                                             75,  650,    0,  280,  3.0,   4.0,  1.5,  true,  '',   'PLACEHOLDER'
 'Fuel + tank (full)',                                  8, 1000,    0,  200,  0.1,   0.1,  0.1,  true,  '',   'PLACEHOLDER'
 'Seat, pedals, controls, steering',                   10,  650,    0,  200,  0.3,   0.5,  0.5,  true,  '',   'PLACEHOLDER'
 'Front wing',                                          5, -350,    0,  150,  0.6,   0.1,  0.6,  true,  '',   'PLACEHOLDER'
 'Rear wing',                                           8, 1900,    0,  850,  1.0,   0.2,  1.0,  true,  '',   'PLACEHOLDER'
 'Undertray, sidepods, bodywork',                      12,  700,    0,  100,  3.0,   5.0,  4.0,  true,  '',   'PLACEHOLDER'
 'Radiator + cooling',                                  7, 1100,  350,  300,  0.1,   0.1,  0.1,  true,  '',   'PLACEHOLDER'
 'Electrics + battery',                                 6, 1250, -350,  200,  0.05,  0.05, 0.05, true,  '',   'PLACEHOLDER'
 'Exhaust',                                             4, 1300,    0,  250,  0.05,  0.1,  0.1,  true,  '',   'PLACEHOLDER'
 'Differential, sprockets, mounts',                     8, 1500,    0,  230,  0.1,   0.1,  0.1,  true,  '',   'PLACEHOLDER'
 'Half shafts',                                         3, 1535,    0,  229,  0.0,   0.1,  0.1,  true,  '',   'PLACEHOLDER'
 'Brake hydraulics, pedal box',                         2,  300,    0,  200,  0.0,   0.0,  0.0,  true,  '',   'PLACEHOLDER'
 'Suspension links, rockers, dampers (sprung share)',   8,  750,    0,  270,  0.5,   1.0,  1.0,  true,  '',   'PLACEHOLDER'
 'Misc: fasteners, looms, ballast allowance',          18,  600,    0,  200,  0.5,   1.0,  1.0,  true,  '',   'PLACEHOLDER'
 'Wheel assembly FL (wheel, tyre, upright, hub, brake)', 9,    0,  610,  229,  0.08,  0.20, 0.08, false, 'FL', 'PLACEHOLDER'
 'Wheel assembly FR',                                   9,    0, -610,  229,  0.08,  0.20, 0.08, false, 'FR', 'PLACEHOLDER'
 'Wheel assembly RL',                                   9, 1535,  590,  229,  0.08,  0.20, 0.08, false, 'RL', 'PLACEHOLDER'
 'Wheel assembly RR',                                   9, 1535, -590,  229,  0.08,  0.20, 0.08, false, 'RR', 'PLACEHOLDER'
};
C = cell2struct(rows, {'name', 'mass_kg', 'x_mm', 'y_mm', 'z_mm', 'Ixx_kgm2', 'Iyy_kgm2', 'Izz_kgm2', 'sprung', 'corner', 'tag'}, 2);
C = C(:)';
end
