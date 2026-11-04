function U = unsprungModel(car, opts)
%UNSPRUNGMODEL Per-corner unsprung (wheel-side) mass, CG height and spin inertia built up from the parts (4 Nov 2026,
% MR004), replacing the 9 kg / 0.20 kg m^2 placeholders. Wheel + tyre + upright + hub + bearings + brake (GP200
% caliper and pads, rotor from its diameter) + fasteners + half of every link that runs from the upright to the frame
% (wishbones, tie rod / toe link, pushrod) + the outboard half of the rear half shaft and its CV.
%
%   U = unsprungModel(car)
%   U = unsprungModel(car, opts)   opts.<part>_kg overrides any part mass (e.g. opts.wheel_kg = 3.3 for a magnesium rim)
%   U.corner(1..4)  FL FR RL RR: .components table (name, mass_kg, r_mm (radius of gyration about the spin axis, mm),
%                   source), .mass_kg, .wheelInertia_kgm2 (spin), .cgHeight_m
%   U.total_kg, U.front_kg / U.rear_kg (per corner)
% SOURCES / ASSUMPTIONS (each row carries its own):
%   tyre      car.tires.mass_kg / identity (MR002E+: Hoosier 20.0x7.5-13 R35B, 5.44 kg); 4.99 kg only if the car has none
%   wheel     13 x 7 aluminium, 3.9 kg (median of the 13 x 7 racing wheels in the 13-inch wheel-weight list,
%             mechdb.com: 3.9 - 5.0 kg; a Keizer 13 x 8 racing wheel is 3.5 kg, magnesium ~3.3 kg) - REPLACE with the team's
%   upright   7075-T6 machined, sized from the kingpin length: a 600 mm2 I-section between the ball joints + a bearing
%             boss (OD 90, ID 72, 40 wide) + caliper lugs and the steering / toe arm (~20 cm3) - ESTIMATE
%   hub       7075 hub with steel studs, 0.55 kg - ESTIMATE (typical FSAE)
%   bearings  two angular-contact / one double-row, 0.30 kg - ESTIMATE
%   caliper   Wilwood GP200 < 1 lb (datasheet FL255) = 0.45 kg + two 4908 pads (40.9 x 45.2 x 7.9 mm) 0.10 kg
%   rotor     steel annulus, Do = car.brakes.rotorDiam_in, pad band 45.2 + 5 mm, 0.25 in thick (GP200), 15 % drilled
%             + 0.15 kg aluminium hat
%   links     half of each link: tube 15.875 x 0.889 (5/8 x 0.035, the suspension schedule's lightest) at its length
%             + one rod end (Aurora MM-5, ~0.05 kg)
%   rear      outboard CV + half of the half shaft: 1.2 kg - ESTIMATE (tripod housing + 22 mm shaft)
% Teaching note: unsprung mass does not change the steady-state cornering limit (the QSS lap sim cannot see it); it
% sets how well the tyre FOLLOWS the road - the wheel-hop frequency sqrt((kt + kw) / mu) and how much the tyre load
% varies over bumps and kerbs (Milliken ch. 21, Guiggiani ch. 9). Spin inertia costs acceleration and braking directly.
if nargin < 2 || isempty(opts), opts = struct(); end
car = carDerive(car);
[hpF, hpR] = carHardpoints(car);
Do = getfield_or(car.brakes, 'rotorDiam_in', 10) * 25.4;
Rw = car.geometry.wheelRadius_m;
keys = {'FL', 'FR', 'RL', 'RR'};
U.corner = struct('name', {}, 'components', {}, 'mass_kg', {}, 'wheelInertia_kgm2', {}, 'cgHeight_m', {});
for k = 1:4
    front = k <= 2; if front, hp = hpF; else, hp = hpR; end
    kp = norm(hp.upper.ballJoint0 - hp.lower.ballJoint0);                   % kingpin length, mm
    rows = cell(0, 4);
    up = 2810e-9 * (600 * kp + pi / 4 * (90^2 - 72^2) * 40 + 20e3);
    Di = Do - 2 * (45.2 + 5); mr = 7.85e-6 * pi / 4 * (Do^2 - Di^2) * 6.35 * 0.85 + 0.15;
    % MR005 (4 Nov 2026): the car's own tyre (MR002E / MR00x: Hoosier 20.0x7.5-13 R35B, 5.44 kg) - was a 20.5x7.0 placeholder
    rows(end + 1, :) = {'tyre', ov(opts, 'tyre', getfield_or(car.tires, 'mass_kg', 4.99)), 0.85 * Rw * 1000, getfield_or(car.tires, 'identity', 'Hoosier 20.5x7.0-13 (placeholder)')};
    rows(end + 1, :) = {'wheel', ov(opts, 'wheel', 3.9), 0.165 * 1000 * 0.85, '13x7 aluminium, mechdb.com 13-in list median - REPLACE with the team wheel'};
    rows(end + 1, :) = {'upright', ov(opts, 'upright', up), 60, sprintf('7075, kingpin %.0f mm, ESTIMATE', kp)};
    rows(end + 1, :) = {'hub', ov(opts, 'hub', 0.55), 40, 'ESTIMATE'};
    rows(end + 1, :) = {'bearings', ov(opts, 'bearings', 0.30), 36, 'ESTIMATE'};
    rows(end + 1, :) = {'caliper + pads', ov(opts, 'caliper', 0.55), Do / 2 - 25, 'Wilwood GP200 < 1 lb (FL255) + 2 pads'};
    rows(end + 1, :) = {'rotor + hat', ov(opts, 'rotor', mr), sqrt((Do^2 + Di^2) / 8), sprintf('steel %.0f mm x 6.35 annulus, 15 %% drilled + 0.15 kg hat', Do)};
    rows(end + 1, :) = {'fasteners, studs, lines', ov(opts, 'fasteners', 0.15), 50, 'ESTIMATE'};
    rows(end + 1, :) = {'links (outboard half)', ov(opts, 'links', linkHalf(hp)), NaN, 'half of each link: 5/8 x 0.035 tube + one MM-5 rod end'};
    if ~front, rows(end + 1, :) = {'CV + half shaft (outboard half)', ov(opts, 'cv', 1.2), 30, 'ESTIMATE (tripod housing + 22 mm shaft)'}; end
    T = cell2table(rows, 'VariableNames', {'name', 'mass_kg', 'r_mm', 'source'});
    spin = T.r_mm; spin(isnan(spin)) = 0;
    Iw = sum(T.mass_kg .* (spin / 1000).^2);
    zc = hp.wheel.center0(3) / 1000;
    U.corner(k) = struct('name', keys{k}, 'components', T, 'mass_kg', sum(T.mass_kg), 'wheelInertia_kgm2', Iw, 'cgHeight_m', zc);
end
U.total_kg = sum([U.corner.mass_kg]); U.front_kg = U.corner(1).mass_kg; U.rear_kg = U.corner(3).mass_kg;
end

function v = ov(opts, n, d)
f = matlab.lang.makeValidName([n '_kg']);
if isfield(opts, f), v = opts.(f); else, v = d; end
end

function m = linkHalf(hp)
kgPerM = 7.85e-6 * pi / 4 * (15.875^2 - (15.875 - 2 * 0.889)^2) * 1000;   % kg/m
L = 0;
for w = {'upper', 'lower'}
    for j = 1:2, L = L + norm(hp.(w{1}).ballJoint0 - hp.(w{1}).legPoints(j, :)); end
end
L = L + norm(hp.tie.outer0 - hp.tie.inner0);
if isfield(hp, 'pushrod') && isfield(hp.pushrod, 'inboardOnArm') && isfield(hp, 'bellcrank')
    L = L + norm(hp.bellcrank.pushrodArmPoint0 - hp.pushrod.inboardOnArm);
end
m = 0.5 * (L / 1000 * kgPerM + 6 * 0.05);
end
