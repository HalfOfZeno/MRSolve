function spec = MR002F()
%MR002F The MR002F car spec: the head of main (MRSolve refactor Step 3, 8 Nov 2026).
%
%   spec = MR002F()          the spec struct (data only; nothing is computed from the car here)
%   car  = buildCar('MR002F')   the car every flow, script and test uses
%
% WHAT THIS IS. One flat list of every value that defines the scored MR002F car, each written ONCE with the
% place it came from. It replaces the five-level "previous, except ..." chain
%   car0 = applyFundamentals(mr005fAero(carMR002Eref()))       carMR002Eref -> carMR002 -> carMR001 -> carDefault
%   car  = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw)  F = r77 front, R = r78 rear, kw = car0's wheel rates
% The values were taken mechanically from that chain's resolved car (dumped 8 Nov 2026) - nothing was changed,
% so buildCar('MR002F') equals the chain field for field (tests/car/test_buildCar_MR002F.m) and scores 368.2661
% FS points (legacy fidelity, bars [700 500]). Known faults are reproduced on purpose and listed in NOTES.md of
% Step 3 for the Step 5 deviation ledger (12.5 kg unsprung placeholder, MR002E mass rows, dropped half-shaft
% straddle, ...). A change to any value is a new commit: next letter (MR002G), parent = this id, a reason code.
%
% FORMAT (MRSolve car spec v1)
%   spec.id / parent / reason / status     lineage header (status 'main' | 'branch' | 'frozen')
%   spec.entries    N x 3 cell {path, value, source}: path = dotted car field ('a.b', 'a.b(k).c'); value = the
%                   value exactly as the car holds it; source = provenance tag (never empty). Two special
%                   values: '<data:NAME>' = the struct in data file NAME (spec.dataFiles), '<repo>/rel/path' =
%                   fullfile(repo root, rel, path) (the chain stored absolute paths). buildCar assigns every
%                   leaf once; a second write to a field, or a write inside / over a written field, is an error.
%   spec.dataFiles  versioned data files (struct array: name, path (repo-relative), sha256, target, source).
%                   sha256 is of the file text with CRLF normalised to LF; buildCar refuses a mismatch.
%   spec.solveConstraints   the corner-solve constraints NOT carried by the scored car (not built into it).
% Units: SI unless the field name says otherwise (_mm, _deg, _Npmm, _NmPerDeg, _kgm2, _in, _lbin ...);
% comments give units for the unsuffixed fields. Hardpoints: mm, origin front-axle midpoint on the ground,
% X rearward, Y left, Z up (left corners).
%
% SOURCE TAGS (the leading word says who wrote the value last in the old chain)
%   carDefault[: builder]   the suite defaults (test fixture since MR001); PLACEHOLDERs live here
%   carMR001 / carMR002 / carMR002Eref   the iteration files (25 Oct / 26 Oct / 2 Nov 2026)
%   ledger <status> <date>: <source>     reports/MR001/ledger.json row (mr001Ledger apply)
%   frameBaseMR002E.*       MR002E CAD rows / frame beam model (chassis/frameBaseMR002E.m)
%   MR002F r77 / r78 solve  the CAD-package corner pair (reports/MR002F, 6 Nov 2026)
%   mr005fAero, applyFundamentals, matchSprings   the 5 Nov 2026 sprint layers (scoring path)
%   derived: ... frozen     a value the chain computed from other fields; frozen here, a Step 4 stage
%                           (layout + mass) will compute it again - see NOTES.md

T = struct( ...
    'cd', 'carDefault', ...
    'mc', 'carDefault: massComponents (PLACEHOLDER row)', ...
    'm1', 'carMR001 (25 Oct 2026)', ...
    'm2', 'carMR002 (26 Oct 2026 frame-driven constraints)', ...
    'me', 'carMR002Eref (MR002E as built in CAD, 2 Nov 2026)', ...
    'cad', 'frameBaseMR002E.cadRows (MR002E CAD mass row, 2 Nov 2026)', ...
    'tot', 'derived: carRederiveTotals -> massProperties(mass.components), frozen at carMR002Eref', ...
    'wheels', 'derived: mr001PlaceWheels (wheel centre = wheelbase / half track / loaded radius), frozen', ...
    'real', 'mr001Set: tag ''REAL'' written on every ledger mass row (also on candidate rows)', ...
    'aero', 'mr005fAero ClA 5.45 target (reports/MR005F/aero_target.mat; CdA = 0.55 + ClA / 3.5)', ...
    'fund', 'applyFundamentals (5 Nov 2026 fundamentals mode)', ...
    'r77', 'MR002F r77 solve (solve_front_car_r77_act75v3.mat, hp)', ...
    'r78', 'MR002F r78 solve (solve_rear_car_r78_act65v3.mat, hp)', ...
    'spr', 'matchSprings to MR002E wheel rates [35.622 42.070] N/mm: nearest catalogue spring 250 lb/in x 0.175127');

spec.id     = 'MR002F';
spec.parent = 'MR002E';
spec.reason = ['MR002E (MR002 front + rev D (b) rear, CAD masses) with the MR002F corner pair from the 6 Nov 2026 CAD ' ...
               'package (front r77 act75v3, rear r78 act65v3), solved in fundamentals mode (applyFundamentals), on the ' ...
               'MR005-F aero target (ClA 5.45) with springs re-matched to the MR002E wheel rates (matchSprings)'];
spec.status = 'main';
spec.format = 'MRSolve car spec v1';
spec.frozen = '2026-11-08: flattened from the old chain''s scored car (refactor Step 3); reproduce-exactly, faults included';

%% Versioned data files (large arrays) -------------------------------------------------------------------------
spec.dataFiles = struct( ...
    'name',   {'hpFront', 'hpRear'}, ...
    'path',   {'data/car/MR002F/hpFront_r77.csv', 'data/car/MR002F/hpRear_r78.csv'}, ...
    'sha256', {'484ffb0fc1404152dd491378350fdf12ab862cc76516010c79af5b6427e4ff34', ...
               'af19423a07589654e0352358b37e39a5de9322f832c16be6ad6d3038b6cb5f9b'}, ...
    'target', {'geometry.hpFront', 'geometry.hpRear'}, ...
    'source', {'reports/MR002F/solve_front_car_r77_act75v3.mat, variable hp (MR002F front corner, CAD package 6 Nov 2026)', ...
               'reports/MR002F/solve_rear_car_r78_act65v3.mat, variable hp (MR002F rear corner, CAD package 6 Nov 2026)'});

E = cell(0, 3);

%% Identity (car.meta; buildCar adds meta.spec, meta.source, meta.specHash) --------------------------------------
E = [E; {
    'meta.name',         'MR002E', 'carMR002Eref (label kept as built: the chain never renamed the car; the spec id MR002F is meta.spec.id)'
    'meta.iteration',    'MR001', 'carMR001 (iteration label, kept as built)'
    'meta.suiteVersion', '1.0.0-phase1', 'carMR001 (copied from carDefault)'
    'meta.hardpointSet', 'MR002 front + rev D (b) rear, CAD masses', 'carMR002Eref (label kept as built: the corners are now r77 + r78)'
    'meta.ledgerFile',   '<repo>/reports/MR001/ledger.json', 'carMR001: mr001Ledger(''file'') with MR001_LEDGER unset (repo path)'
}];

%% Solver selection ----------------------------------------------------------------------------------------------
E = [E; {
    'model', 'qss', T.cd
}];

%% Geometry (m unless suffixed; hardpoints in mm, left corners, from the versioned data files) -------------------
E = [E; {
    'geometry.hpFront',                 '<data:hpFront>', T.r77   % left corner, mm; 30 leaves from data/car/MR002F/hpFront_r77.csv
    'geometry.hpRear',                  '<data:hpRear>', T.r78   % left corner, mm; 31 leaves from data/car/MR002F/hpRear_r78.csv
    'geometry.wheelbase_m',             1.55, 'ledger candidate 2026-10-25: stageDimensions'
    'geometry.trackFront_m',            1.25, 'ledger candidate 2026-10-25: stageDimensions (widest in the grid: lateral load transfer)'
    'geometry.trackRear_m',             1.21, 'ledger candidate 2026-10-25: stageDimensions (rear/front ratio kept 0.967)'
    'geometry.wheelbaseBallJoint_mm',   1622.7509052255848, 'derived: mr005fSetFront hpRear.lower.ballJoint0(1) - hpFront.lower.ballJoint0(1), frozen'
    'geometry.wheelRadius_m',           0.255832, 'derived: carMR001 loadedRadius = unloadedDiameter/2000 - (total_kg g/4)/verticalRate at the post-ledger (pre-MR002E) mass, frozen'
    'geometry.tireSectionWidth_m',      0.239, 'ledger confirmed 2026-10-25: Hoosier 2026 Spec Tire Catalog (metric), item 43167 row'
    'geometry.overallWidthAllowance_m', 0.259, 'derived: carRederiveTotals tireSectionWidth_m + 0.02, frozen'
    'geometry.overallWidth_m',          1.509, 'derived: carRederiveTotals max(trackFront_m, trackRear_m) + overallWidthAllowance_m, frozen'
    'geometry.rimRadius_m',             0.1651, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
}];

%% Mass (scalars, then the component table) ----------------------------------------------------------------------
E = [E; {
    'mass.car_kg',                              238.8, T.tot
    'mass.driver_kg',                           75, 'carMR002Eref (= ledger confirmed 2026-10-25: team)'
    'mass.total_kg',                            313.8, 'derived: carRederiveTotals car_kg + driver_kg, frozen'
    'mass.frontFraction',                       0.38559427619811271, T.tot   % -
    'mass.cgHeight_m',                          0.31768706182281703, T.tot
    'mass.unsprungPerCorner_kg',                12.5, 'derived: carRederiveTotals -> massProperties(mass.components), frozen at carMR002Eref [= the 12.5 kg ledger wheel-row estimate: known fault, Step 5]'
    'mass.unsprungCgHeight_m',                  0.255832, T.tot
    'mass.Izz_kgm2',                            113.16723535627789, T.tot
    'mass.Ixx_kgm2',                            24.869243908779382, T.tot
    'mass.Iyy_kgm2',                            73.362116406125864, T.tot
    'mass.wheelInertia_kgm2',                   0.2, T.tot
    'mass.useComponents',                       true, 'carMR002Eref (= ledger confirmed 2026-10-25: the component table is the mass model)'
    'mass.fromComponents.car_kg',               238.8, T.tot
    'mass.fromComponents.frontFraction',        0.38559427619811271, T.tot
    'mass.fromComponents.cgHeight_m',           0.31768706182281703, T.tot
    'mass.fromComponents.Izz_kgm2',             113.16723535627789, T.tot
    'mass.fromComponents.Ixx_kgm2',             24.869243908779382, T.tot
    'mass.fromComponents.Iyy_kgm2',             73.362116406125864, T.tot
    'mass.fromComponents.unsprungPerCorner_kg', 12.5, T.tot
    'mass.fromComponents.unsprungCgHeight_m',   0.255832, T.tot
    'mass.fromComponents.wheelInertia_kgm2',    0.2, T.tot
}];

% mass.components: the component table (mass/massProperties.m turns it into the mass scalars above).
% Columns: name | mass kg | x y z mm (X rearward from the front axle, Y left, Z up) | Ixx Iyy Izz kg m^2 about
% the item's own CG | sprung | corner | tag | source of the mass | source of x y z | source of the tag.
% name, inertias, sprung and corner come from carDefault: massComponents for every row (T.mc).
C = {
    'Chassis frame (steel spaceframe)', 32.8, 841, 0, 384, 6, 12, 8, true, '', 'CAD', ...
        T.cad, 'frameBaseMR002E.cadRows x, z (MR002E CAD); y: massComponents', T.cad
    'Engine + gearbox (CBR600RR, dry)', 58, 1385, 0, 270, 3, 4, 2.5, true, '', 'CAD', ...
        T.cad, 'frameBaseMR002E.cadRows x, z (MR002E CAD); y: massComponents', T.cad
    'Driver', 75, 813, 0, 444, 3, 4, 1.5, true, '', 'CAD', ...
        T.cad, 'frameBaseMR002E.cadRows x, z (MR002E CAD); y: massComponents', T.cad
    'Fuel + tank (full)', 8, 1000, 0, 200, 0.1, 0.1, 0.1, true, '', 'PLACEHOLDER', ...
        T.mc, T.mc, T.mc
    'Seat, pedals, controls, steering', 10, 650, 0, 200, 0.3, 0.5, 0.5, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Front wing', 5, -350, 0, 150, 0.6, 0.1, 0.6, true, '', 'PLACEHOLDER', ...
        T.mc, T.mc, T.mc
    'Rear wing', 8, 1900, 0, 850, 1, 0.2, 1, true, '', 'PLACEHOLDER', ...
        T.mc, T.mc, T.mc
    'Undertray, sidepods, bodywork', 12, 700, 0, 100, 3, 5, 4, true, '', 'PLACEHOLDER', ...
        T.mc, T.mc, T.mc
    'Radiator + cooling', 7, 1100, 350, 300, 0.1, 0.1, 0.1, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Electrics + battery', 5, 1250, -350, 200, 0.05, 0.05, 0.05, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: BS Battery BSLi-04/06 datasheet', T.mc, T.real
    'Exhaust', 4, 1300, 0, 250, 0.05, 0.1, 0.1, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Differential, sprockets, mounts', 8, 1712, 0, 255.8, 0.1, 0.1, 0.1, true, '', 'CAD', ...
        T.cad, 'frameBaseMR002E.cadRows x, z (MR002E CAD); y: massComponents', T.cad
    'Half shafts', 3, 1535, 0, 229, 0, 0.1, 0.1, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Brake hydraulics, pedal box', 2, 300, 0, 200, 0, 0, 0, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Suspension links, rockers, dampers (sprung share)', 8, 750, 0, 270, 0.5, 1, 1, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Misc: fasteners, looms, ballast allowance', 18, 600, 0, 200, 0.5, 1, 1, true, '', 'REAL', ...
        'ledger candidate 2026-10-25: team (user, 25 Oct 2026)', T.mc, T.real
    'Wheel assembly FL (wheel, tyre, upright, hub, brake)', 12.5, 0, 625, 255.832, 0.08, 0.2, 0.08, false, 'FL', 'REAL', ...
        'ledger candidate 2026-10-25: estimate for a 13 in corner: tyre 5.44', T.wheels, T.real
    'Wheel assembly FR', 12.5, 0, -625, 255.832, 0.08, 0.2, 0.08, false, 'FR', 'REAL', ...
        'ledger candidate 2026-10-25: estimate for a 13 in corner: tyre 5.44', T.wheels, T.real
    'Wheel assembly RL', 12.5, 1550, 605, 255.832, 0.08, 0.2, 0.08, false, 'RL', 'REAL', ...
        'ledger candidate 2026-10-25: estimate for a 13 in corner: tyre 5.44', T.wheels, T.real
    'Wheel assembly RR', 12.5, 1550, -605, 255.832, 0.08, 0.2, 0.08, false, 'RR', 'REAL', ...
        'ledger candidate 2026-10-25: estimate for a 13 in corner: tyre 5.44', T.wheels, T.real
};
F = {'name', 'mass_kg', 'x_mm', 'y_mm', 'z_mm', 'Ixx_kgm2', 'Iyy_kgm2', 'Izz_kgm2', 'sprung', 'corner', 'tag'};
srcCol = [4 1 2 2 2 4 4 4 4 4 3];   % per field: 1 mass source, 2 position source, 3 tag source, 4 massComponents
for k = 1:size(C, 1)
    src = [C(k, 12:14), {T.mc}];
    for j = 1:numel(F)
        E(end + 1, :) = {sprintf('mass.components(%d).%s', k, F{j}), C{k, j}, src{srcCol(j)}}; %#ok<AGROW>
    end
end

%% Setup ---------------------------------------------------------------------------------------------------------
E = [E; {
    'setup.springRateFront_Npmm',       43.78175, T.spr
    'setup.springRateRear_Npmm',        43.78175, T.spr
    'setup.arbFront_NmPerDeg',          691.07440807064756, 'ledger candidate 2026-10-26: optimizeSetup run 4, 25 Oct 2026'
    'setup.arbRear_NmPerDeg',           213.51068168712328, 'ledger candidate 2026-10-26: optimizeSetup run 4, 25 Oct 2026'
    'setup.arbArm_mm',                  100, T.cd
    'setup.arbBarLength_mm',            500, T.cd
    'setup.arbMotionRatio',             1, T.cd
    'setup.staticCamberFront_deg',      -3.0311888873143009, 'ledger candidate 2026-10-26: optimizeSetup run 4, 25 Oct 2026'
    'setup.staticCamberRear_deg',       -1.5815186554261842, 'ledger candidate 2026-10-26: optimizeSetup run 4, 25 Oct 2026'
    'setup.staticToeFront_deg',         0, T.cd
    'setup.staticToeRear_deg',          0, T.cd
    'setup.brakeBiasFront',             0.67223420362667274, 'ledger candidate 2026-10-26: optimizeSetup run 4, 25 Oct 2026'   % front share, -
    'setup.rideHeightCompressionFrac',  0.35, 'ledger candidate 2026-10-25: damper stroke used at ride height: 30-40 %'
    'setup.designWheelTravel_mm',       [-25  25], T.cd
    'setup.damper.model',               'Ohlins TTX25 MkII (2015)', 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'setup.damper.valveSpec',           'C12/R12 (factory FSAE/QM delivery spec)', T.cd
    'setup.damper.valveSpecOptions',    {'C11/R11', 'C12/R12', 'C13/R13', 'C21/R21', 'C22/R22', 'C23/R23'}, T.cd
    'setup.damper.LSClickOptions',      [0  2  4  6  10  15  25], T.cd
    'setup.damper.HSTurnOptions',       [0  1  2  3  4.3], T.cd
    'setup.damper.LSClicksFromClosed',  10, T.cd   % clicks
    'setup.damper.HSTurnsFromOpen',     2, T.cd   % turns
    'setup.damper.stroke_mm',           57, T.cd
    'setup.damper.lengthExtended_mm',   200, T.cd
    'setup.damper.lengthCompressed_mm', 143, T.cd
    'setup.damper.weight_g',            394, T.cd
    'setup.damper.bearingId_mm',        8, T.cd
    'setup.damper.bearingWidth_mm',     8, T.cd
    'setup.damper.bearingOd_mm',        15, T.cd
    'setup.damper.dynoDataPath',        '', T.cd
    'setup.springCatalog_lbin',         [250  300  350  400  450  500  550  600  650  700  750], T.cd   % lb/in
}];

%% Tyres ---------------------------------------------------------------------------------------------------------
E = [E; {
    'tires.model',                              'mf52', 'carDefault: tire_params_mf52'
    'tires.name',                               'Hoosier-class 18x7.5-10 slick PRIOR on asphalt (NOT team TTC data)', 'carDefault: tire_params_prior'
    'tires.Fz0',                                1000, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'   % N
    'tires.R0',                                 0.2286, 'carDefault: tire_params_mf52 [stale: 10 in tyre radius, the car runs the 523 mm Hoosier - NOTES]'   % m
    'tires.pCy1',                               1.4, 'carDefault: tire_params_mf52'
    'tires.pDy1',                               1.5, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'
    'tires.pDy2',                               -0.35, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'
    'tires.pDy3',                               18, 'carDefault: tire_params_mf52'
    'tires.pEy1',                               -1.5, 'carDefault: tire_params_mf52'
    'tires.pEy2',                               -0.3, 'carDefault: tire_params_mf52'
    'tires.pKy1',                               33, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'
    'tires.pKy2',                               2.2, 'carDefault: tire_params_mf52'
    'tires.pKy3',                               0.1, 'carDefault: tire_params_mf52'
    'tires.pHy1',                               0, 'carDefault: tire_params_mf52'
    'tires.pHy2',                               0, 'carDefault: tire_params_mf52'
    'tires.pHy3',                               -0.05, 'carDefault: tire_params_mf52'
    'tires.pVy1',                               0, 'carDefault: tire_params_mf52'
    'tires.pVy2',                               0, 'carDefault: tire_params_mf52'
    'tires.pVy3',                               -3.3, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'   % 1/rad
    'tires.pVy4',                               0.6, 'carDefault: tire_params_mf52'
    'tires.pCx1',                               1.6, 'carDefault: tire_params_mf52'
    'tires.pDx1',                               1.62, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'
    'tires.pDx2',                               -0.3, 'ledger candidate 2026-10-25: tires/tire_params_prior.m: Hoosier-class slick prior with its...'
    'tires.pEx1',                               -0.5, 'carDefault: tire_params_mf52'
    'tires.pEx2',                               0, 'carDefault: tire_params_mf52'
    'tires.pEx3',                               0, 'carDefault: tire_params_mf52'
    'tires.pKx1',                               25, 'carDefault: tire_params_mf52'
    'tires.pKx2',                               -1, 'carDefault: tire_params_mf52'
    'tires.pKx3',                               0.2, 'carDefault: tire_params_mf52'
    'tires.pHx1',                               0, 'carDefault: tire_params_mf52'
    'tires.pVx1',                               0, 'carDefault: tire_params_mf52'
    'tires.rBx1',                               12, 'carDefault: tire_params_mf52'
    'tires.rBx2',                               10, 'carDefault: tire_params_mf52'
    'tires.rCx1',                               1, 'carDefault: tire_params_mf52'
    'tires.rBy1',                               8, 'carDefault: tire_params_mf52'
    'tires.rBy2',                               6, 'carDefault: tire_params_mf52'
    'tires.rCy1',                               1, 'carDefault: tire_params_mf52'
    'tires.qDz1',                               0.1, 'carDefault: tire_params_mf52'
    'tires.qDz2',                               -0.02, 'carDefault: tire_params_mf52'
    'tires.qBz1',                               8, 'carDefault: tire_params_mf52'
    'tires.qCz1',                               1.2, 'carDefault: tire_params_mf52'
    'tires.sigma_y0',                           0.3, 'carDefault: tire_params_mf52'   % m
    'tires.sigma_x0',                           0.15, 'carDefault: tire_params_mf52'   % m
    'tires.ellipse_exp',                        2, 'carDefault: tire_params_mf52'
    'tires.valid.Fz',                           [150  2500], 'carDefault: tire_params_mf52'   % N
    'tires.valid.alpha_deg',                    15, 'carDefault: tire_params_mf52'
    'tires.valid.kappa',                        0.3, 'carDefault: tire_params_mf52'
    'tires.valid.camber_deg',                   [-6  6], 'carDefault: tire_params_mf52'
    'tires.muy0',                               1.5, 'carDefault: tire_params_prior'
    'tires.mux0',                               1.62, 'carDefault: tire_params_prior'
    'tires.unc.lambdaMu',                       [0.85  1.08], 'carDefault: tire_params_prior'
    'tires.unc.loadSens',                       [-0.24  -0.15], 'carDefault: tire_params_prior'
    'tires.unc.pKy1scale',                      [0.75  1.25], 'carDefault: tire_params_prior'
    'tires.unc.pDy3',                           [12  24], 'carDefault: tire_params_prior'
    'tires.unc.pKx1scale',                      [0.75  1.25], 'carDefault: tire_params_prior'
    'tires.unc.sigmaScale',                     [0.7  1.4], 'carDefault: tire_params_prior'
    'tires.unc.note',                           'Bounds are engineering judgement for an un-tested Hoosier-class slick on asphalt; replace by fitTireModel on TTC data and delete tp.unc when real data exist.', 'carDefault: tire_params_prior'
    'tires.prior.muY_at_Fz0',                   1.5, 'carDefault: tire_params_prior'
    'tires.prior.muX_at_Fz0',                   1.62, 'carDefault: tire_params_prior'
    'tires.prior.basis',                        'asphalt, 12 psi, warm, 18.0x7.5-10 on 7 in rim', 'carDefault: tire_params_prior'
    'tires.muyAssumed',                         1.4, T.cd
    'tires.verticalRate_Npmm',                  135, 'ledger candidate 2026-10-25: Hoosier spring-rate data, 20.0x7.5-13'
    'tires.rollingResistanceCoeff',             0.015, 'ledger candidate 2026-10-25: bias racing slick on asphalt, typical 0.012-0.02'
    'tires.thermal.enabled',                    false, T.cd
    'tires.thermal.heatCapacity_JpK',           2500, 'ledger candidate 2026-10-25: thermal model OFF by default'
    'tires.thermal.convection0_WpK',            15, 'ledger candidate 2026-10-25: thermal model OFF by default'
    'tires.thermal.convectionPerSpeed_WpKpmps', 3, T.cd   % W/K per m/s
    'tires.thermal.ambient_C',                  25, T.cd
    'tires.thermal.initial_C',                  25, T.cd
    'tires.thermal.optimum_C',                  75, 'ledger candidate 2026-10-25: thermal model OFF by default'
    'tires.thermal.width_C',                    40, 'ledger candidate 2026-10-25: thermal model OFF by default'
    'tires.thermal.gripLoss',                   0.2, 'ledger candidate 2026-10-25: thermal model OFF by default'
    'tires.identity',                           'Hoosier 20.0x7.5-13 R35B (H43167R35B), 13 in', 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'tires.unloadedDiameter_mm',                523, 'ledger confirmed 2026-10-25: Hoosier 2026 Spec Tire Catalog (metric), item 43167 row'
    'tires.treadWidth_mm',                      203, 'ledger confirmed 2026-10-25: Hoosier 2026 Spec Tire Catalog (metric), item 43167 row'
    'tires.rimWidth_in',                        8, 'ledger candidate 2026-10-25: Hoosier 2026 Spec Tire Catalog (metric), item 43167 row'   % in
    'tires.mass_kg',                            5.44308, 'ledger confirmed 2026-10-25: Hoosier 2026 Spec Tire Catalog (metric), item 43167 row'
}];

%% Aero ----------------------------------------------------------------------------------------------------------
E = [E; {
    'aero.CL',                         5.447379999999999, T.aero   % CL x A = ClA, m^2 (A = 1)
    'aero.CD',                         2.1063942857142854, T.aero   % CD x A = CdA, m^2 (A = 1)
    'aero.A',                          1, 'carDefault: aero_params_default'   % m^2
    'aero.CoP_front_frac',             0.35, 'ledger candidate 2026-10-25: designAero 24 Oct 2026'   % front share of downforce, -
    'aero.rho_air',                    1.225, 'carDefault: aero_params_default'   % kg/m^3
    'aero.pitch_sensitivity_CL_per_g', 0, 'carDefault: aero_params_default'
    'aero.pitch_sensitivity_CD_per_g', 0, 'carDefault: aero_params_default'
    'aero.rideHeightFront_mm',         35, 'carDefault: aero_params_default'
    'aero.rideHeightRear_mm',          45, 'carDefault: aero_params_default'
    'aero.map.enabled',                true, 'carDefault: aero_params_default'
    'aero.map.hF_mm',                  [0  100], 'carDefault: aero_params_default'
    'aero.map.hR_mm',                  [0  100], 'carDefault: aero_params_default'
    'aero.map.ClA',                    [2.2  2.2; 2.2  2.2], 'carDefault: aero_params_default [flat map at the 2.2 placeholder, stale vs aero.CL - NOTES]'   % m^2
    'aero.map.CdA',                    [1  1; 1  1], 'carDefault: aero_params_default [flat map at the 1.0 placeholder, stale vs aero.CD - NOTES]'   % m^2
    'aero.map.CoP',                    [0.45  0.45; 0.45  0.45], 'carDefault: aero_params_default [flat map at 0.45, stale vs aero.CoP_front_frac - NOTES]'
    'aero.map.source',                 'flat (constants at every ride height)', 'carDefault: aero_params_default'
    'aero.rearWing.angle_deg',         8, 'carDefault: aero_params_default'
    'aero.rearWing.ref_deg',           8, 'carDefault: aero_params_default'
    'aero.rearWing.dClA_per_deg',      0.04, 'carDefault: aero_params_default'   % m^2/deg
    'aero.rearWing.dCdA_per_deg',      0.012, 'carDefault: aero_params_default'   % m^2/deg
    'aero.rearWing.dCoP_per_deg',      -0.006, 'carDefault: aero_params_default'   % 1/deg
}];

%% Powertrain ----------------------------------------------------------------------------------------------------
E = [E; {
    'powertrain.engine.displacement_cc',             599, 'carDefault: engine_params_default'
    'powertrain.engine.redline_rpm',                 15300, 'ledger candidate 2026-10-25: Guhl Motors 2003-2006 chart: stock rev limit 15300 rpm (APE: 15000)'
    'powertrain.engine.idle_rpm',                    1300, 'carDefault: engine_params_default'
    'powertrain.engine.min_usable_rpm',              4000, 'carDefault: engine_params_default'
    'powertrain.engine.launch_rpm',                  9500, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.fuel',                        'gasoline', 'carDefault: engine_params_default'
    'powertrain.engine.restrictor_d_mm',             20, 'ledger confirmed 2026-10-25: IC.2.4.3.a (gasoline) - rule'
    'powertrain.engine.legacy_restrictor_model',     false, 'carDefault: engine_params_default'
    'powertrain.engine.restrictor_Cd',               0.97, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.eta_rec',                     0.85, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.pulse_factor',                0.92, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.beta',                        0.86, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.isfc_kg_per_kWh',             0.245, 'carDefault: engine_params_default'
    'powertrain.engine.afr',                         12.8, 'carDefault: engine_params_default'
    'powertrain.engine.friction_fmep_a_bar',         0.4, 'carDefault: engine_params_default'
    'powertrain.engine.friction_fmep_b_bar_per_mps', 0.06, 'carDefault: engine_params_default'   % bar per m/s piston speed
    'powertrain.engine.stroke_m',                    0.0425, 'carDefault: engine_params_default'
    'powertrain.engine.restrictor_Cd_eff',           0.62, 'carDefault: engine_params_default'
    'powertrain.engine.intake_VE',                   0.9, 'carDefault: engine_params_default'
    'powertrain.engine.ambient_P0_Pa',               101325, 'carDefault: engine_params_default'
    'powertrain.engine.ambient_T0_K',                298, 'carDefault: engine_params_default'
    'powertrain.engine.launch_rpm_auto',             true, 'carDefault: engine_params_default'
    'powertrain.engine.BSFC_g_per_kWh',              400, 'carDefault: engine_params_default'
    'powertrain.engine.gasoline_density_kg_per_L',   0.745, 'carDefault: engine_params_default'
    'powertrain.engine.gasoline_CO2_kg_per_L',       2.31, 'carDefault: engine_params_default'
    'powertrain.engine.E85_CO2_kg_per_L',            1.65, 'carDefault: engine_params_default'
    'powertrain.engine.dyno_csv_path',               '<repo>/powertrain/engine/cbr600rr_dyno.csv', 'carDefault: engine_params_default (repo path)'
    'powertrain.engine.dyno_restricted_csv_path',    '<repo>/powertrain/engine/cbr600rr_dyno_restricted.csv', 'carDefault: engine_params_default (repo path)'
    'powertrain.engine.identity',                    'Honda CBR600RR 2006 (PC37/PC37A, 599 cc)', 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.engine.dynoCsv',                     'powertrain/engine/cbr600rr_dyno.csv (unrestricted, 2006 bike, Akrapovic SuperFlow)', 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.driveline.primary_reduction',        2.1111111111111112, 'ledger candidate 2026-10-25: APE Race Parts 2005 CBR600RR spec sheet'   % -
    'powertrain.driveline.gear_ratios',              [2.6666666666666665  1.9375  1.6111111111111112  1.4090909090909092  1.2608695652173914  1.1666666666666667], 'ledger candidate 2026-10-25: APE Race Parts 2005 CBR600RR spec sheet'   % -, 1st..6th
    'powertrain.driveline.final_drive',              4, 'carDefault: driveline_params_default'
    'powertrain.driveline.driveline_efficiency',     0.92, 'ledger candidate 2026-10-25: engineering estimate: primary gear mesh 0.98 x gearbox pair 0.97 x...'
    'powertrain.driveline.n_gears',                  6, 'mr001Set: numel(gear_ratios) after the ledger gear rows'
    'powertrain.driveline.crank_inertia_kgm2',       0.006, 'carDefault: driveline_params_default'
    'powertrain.driveline.shiftCutInQSS',            true, 'carDefault: driveline_params_default'
    'powertrain.driveline.shift_cut_s',              0.05, 'ledger candidate 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.driveline.diff_type',                'lsd', 'carDefault: driveline_params_default'
    'powertrain.driveline.diff_torque_bias_ratio',   2.5, 'ledger candidate 2026-10-25: Drexler M-Diff Formula Student'
    'powertrain.driveline.lsd.rampDrive_deg',        45, 'carDefault: driveline_params_default (8 Nov 2026 clutch-pack LSD; PLACEHOLDER until Drexler ramp set known)'
    'powertrain.driveline.lsd.rampCoast_deg',        60, 'carDefault: driveline_params_default (8 Nov 2026 clutch-pack LSD; PLACEHOLDER)'
    'powertrain.driveline.lsd.preload_Nm',           35, 'carDefault: driveline_params_default (8 Nov 2026 clutch-pack LSD; PLACEHOLDER, measure breakaway torque)'
    'powertrain.driveline.cutKeepsFriction',         false, 'carDefault: driveline_params_default (8 Nov 2026 ignition-cut model)'
    'powertrain.driveline.frontSprocketTeeth',       13, T.cd
    'powertrain.driveline.rearSprocketTeeth',        52, T.cd
    'powertrain.driveline.chainPitch_mm',            15.875, 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'powertrain.driveline.chainCentreTarget_mm',     400, T.cd
    'powertrain.driveLayout',                        'RWD', T.cd
    'powertrain.rearDriveBias',                      1, T.cd
    'powertrain.rearDriveInboard',                   true, T.cd
}];

%% Brakes --------------------------------------------------------------------------------------------------------
E = [E; {
    'brakes.caliper',            'Wilwood GP200 (vehicle/wilwood_gp200_caliper.m)', T.cd
    'brakes.pedalForceMax_N',    668, 'ledger candidate 2026-10-25: ergonomics: ~150 lbf max comfortable braking effort'
    'brakes.pedalRatio',         5, T.cd
    'brakes.MCBore_in',          0.7, T.cd
    'brakes.padMu',              0.45, 'ledger candidate 2026-10-25: Wilwood BP-10/PolyMatrix class pad on steel/cast iron, warm'
    'brakes.rotorDiam_in',       10, 'ledger candidate 2026-10-25: team 25 Oct 2026: Wilwood calipers'
    'brakes.rotorEffRadiusFrac', 0.872, T.cd
    'brakes.MCLayout',           'balance_bar', T.cd
    'brakes.balanceBarFront',    [], T.cd
    'brakes.frontInboard',       false, T.cd
    'brakes.rearInboard',        false, T.cd
}];

%% Steering ------------------------------------------------------------------------------------------------------
E = [E; {
    'steering.rackModel',            'Narrco 15T', 'ledger confirmed 2026-10-25: team (user, 25 Oct 2026)'
    'steering.rackTravel_mm',        105.45599999999999, 'carDefault: DECISION 24 Oct 2026, 1.2 handwheel turns x 87.88 mm/turn'
    'steering.steerOuterDegPerG',    16.666666666666668, T.cd   % deg/g
    'steering.rackMmPerTurn',        87.88, 'ledger confirmed 2026-10-25: Narrco 15T (team-confirmed rack)'   % mm/turn
    'steering.wheelDiameter_mm',     254, 'ledger candidate 2026-10-25: V.3.3.4 near-circular; 250-260 mm typical FSAE'
    'steering.wheelCentre_mm',       [635  0  620], 'ledger candidate 2026-10-25: team (doc comment 25 Oct 2026): size the cockpit reach for the... | ledger confirmed 2026-10-25: team: keep'
    'steering.pinion_mm',            [], T.cd
    'steering.efficiency',           0.85, 'ledger confirmed 2026-10-25: team: keep'
    'steering.freePlay_deg',         3, 'ledger confirmed 2026-10-25: team: keep'
    'steering.stiffness_NmPerDeg',   40, 'ledger candidate 2026-10-25: PLACEHOLDER; measure the column + rack wind-up with the wheels clamped'
    'steering.rackXRange_mm',        [-290  -150], T.m2
    'steering.rackAheadOfFrontHoop', true, T.m2
}];

%% Chassis envelope and the corner-solve constraints the scored car carries --------------------------------------
E = [E; {
    'chassis.frontHoopX_mm',               416, T.m2
    'chassis.mainHoopX_mm',                1238.9, 'carMR002Eref: rev D (b) leaned Main Hoop'
    'chassis.sideHalfWidth_mm',            200, T.m2
    'chassis.sideWallDepth_mm',            40, T.cd
    'chassis.lowerSISHeight_mm',           75, 'ledger confirmed 2026-10-25: V.1.4.2 (<= 90, should be <= 75) - team: keep'
    'chassis.cvMaxAngle_deg',              22, 'ledger confirmed 2026-10-25: team: keep'
    'chassis.torsionalStiffness_NmPerDeg', 2302, 'frameBaseMR002E.frame.K (MR002E beam model)'
    'chassis.massPerStiffness_kgPerNmDeg', 0.004, 'ledger candidate 2026-10-25: Deakin 2000 / engrxiv FSAE frame FEA (2268 N m/deg at 35.5 kg)'
    'chassis.sisHeight_mm',                345, 'ledger confirmed 2026-10-25: team: keep'
    'chassis.pickupStandoff_mm',           [15  40], 'applyFundamentals: suite default (= ledger confirmed 2026-10-25; overwrites carMR002 [12 25])'
    'chassis.sideHalfWidthRear_mm',        253, T.m2
    'chassis.actuationBoxFront_mm',        [-100  350; 30  180; 75  420], 'ledger candidate 2026-10-25: derived 25 Oct 2026: run2 put the rack 217 mm ahead of the axle...'   % [xmin xmax; ymin ymax; zmin zmax] mm
    'chassis.frontHoopHalfWidth_mm',       212.5, T.m2
    'chassis.mainHoopHalfWidth_mm',        270, T.m2
    'chassis.rearPostX_mm',                1720, 'carMR002Eref: rev D (b) rear post X 1720 (overwrites carMR002 1660 and env MR002_POSTX)'
    'chassis.sisBand_mm',                  [339  394], T.m2
    'chassis.hoopBaseBand_mm',             [83  200], T.m2
    'chassis.halfShaftZ_mm',               255.8, 'carMR002 (its only solve consumer, cornerBoxRear_mm, was removed by applyFundamentals)'
    'chassis.mainHoopLean_deg',            8.5, 'carMR002Eref: rev D (b) leaned Main Hoop'
}];

%% Design limits / targets of the corner solve -------------------------------------------------------------------
E = [E; {
    'design.apexAngleRange_deg',         [55  78], T.m2
    'design.maxPivotInclination_deg',    15, 'ledger confirmed 2026-10-25: team: performance/structural - keep (anti-dive/squat freedom)'
    'design.kingpinLengthMin_mm',        150, 'ledger confirmed 2026-10-25: team: keep (upright stiffness)'
    'design.maxHeaveCamber_deg',         1, 'ledger candidate 2026-10-25: design target: camber change over 25 mm of heave guards braking /...'
    'design.minGroundClearance_mm',      25, 'ledger candidate 2026-10-25: V.1.4.1 (no number in the rule): 25 mm at the lowest suspension...'
    'design.rcMigrationTol_mm',          10, T.cd
    'design.tyreClearance_mm',           5, 'ledger confirmed 2026-10-25: team: keep'
    'design.travelDesign_mm',            [-30  30], 'ledger candidate 2026-10-25: V.3.1.1: >= 50 mm usable | ledger candidate 2026-10-25: V.3.1.1'
    'design.rideFreqTarget_Hz',          [3  3.2], 'ledger candidate 2026-10-25: aero-car platform: FSAE aero cars 2.8-3.5 Hz | ledger candidate 2026-10-25: rear 5-10 % above the front for flat ride (Smith ch. 4)'
    'design.rollGradientTarget_degPerG', 0.8, 'ledger candidate 2026-10-25: Milliken: race cars 0.5-1.0 deg/g; aero platform favours the low end'
    'design.rearBumpSteerFirst',         true, 'carMR001 (= carDefault: DECISION 24 Oct 2026)'
    'design.fundamentals',               true, T.fund
}];

%% Suspension structure ------------------------------------------------------------------------------------------
E = [E; {
    'structure.loadFactors.bumpG',                3, 'ledger candidate 2026-10-25: structure load cases: keep the suite defaults'   % g
    'structure.loadFactors.curbVerticalG',        3, 'ledger candidate 2026-10-25: structure load cases: keep the suite defaults'   % g
    'structure.loadFactors.curbLateralG',         2, 'ledger candidate 2026-10-25: structure load cases: keep the suite defaults'   % g
    'structure.loadFactors.ggvMargin',            1, 'ledger candidate 2026-10-25: structure load cases: keep the suite defaults'
    'structure.safetyFactor',                     2, 'ledger candidate 2026-10-25: typical FSAE suspension member SF 1.5-3 on yield + Euler buckling'
    'structure.bucklingK',                        1, 'ledger candidate 2026-10-25: structure load cases: keep the suite defaults'
    'structure.material.name',                    '4130 normalised', 'carDefault: structureDefaults'
    'structure.material.E_MPa',                   205000, 'carDefault: structureDefaults'
    'structure.material.yield_MPa',               435, 'carDefault: structureDefaults'
    'structure.material.density_kgm3',            7850, 'carDefault: structureDefaults'
    'structure.catalogue',                        [12.7  0.889; 15.875  0.889; 19.05  0.889; 22.225  0.889; 25.4  0.889; 12.7  1.245; 15.875  1.245; 19.05  1.245; 22.225  1.245; 25.4  1.245; 12.7  1.651; 15.875  1.651; 19.05  1.651; 22.225  1.651; 25.4  1.651], 'carDefault: structureDefaults'   % [OD wall] mm, 4130 imperial sizes
    'structure.speeds_mps',                       [10  15  20  25  30], 'carDefault: structureDefaults'   % m/s
    'structure.compliance.model',                 'derived', 'carMR001 (seed wishbones have a sane apex: derived compliance)'
    'structure.compliance.linkTube_mm',           [15.875  1.245], T.cd
    'structure.compliance.rodEndStiffness_Npmm',  25000, 'ledger candidate 2026-10-25: PLACEHOLDER stiffness'
    'structure.compliance.pickupStiffness_Npmm',  15000, 'ledger candidate 2026-10-25: PLACEHOLDER stiffness'
    'structure.compliance.uprightStiffness_Npmm', 40000, 'ledger candidate 2026-10-25: PLACEHOLDER until the upright is designed'
}];

%% Reference conditions ------------------------------------------------------------------------------------------
E = [E; {
    'ref.latAccel_g',         1.5, T.cd
    'ref.wheelVelocity_mmps', 150, T.cd
}];

%% Solver numerics -----------------------------------------------------------------------------------------------
E = [E; {
    'sim.V_grid_mps',           0:0.25:45, 'carDefault (same expression)'
    'sim.n_loops',              3, T.cd
    'sim.mesh_m',               1, T.cd
    'sim.kinThetaVec_deg',      linspace(-25, 25, 101), 'carDefault (same expression)'
    'sim.racingLine.enabled',   false, T.cd
    'sim.racingLine.method',    'time', T.cd
    'sim.racingLine.maxIter',   3, T.cd
    'sim.racingLine.smoothing', 0, T.cd
    'sim.racingLine.margin_m',  1.0545, 'derived: carMR001 0.3 + overallWidth_m / 2, frozen'
    'sim.racingLine.cache',     true, T.cd
}];

%% Driver model --------------------------------------------------------------------------------------------------
E = [E; {
    'driver.skill',              1, 'ledger confirmed 2026-10-25: reference: the perfect QSS driver'
    'driver.previewTime_s',      0.25, 'ledger confirmed 2026-10-25: transient driver model default - keep'
    'driver.steerRateMax_degps', 1000, 'ledger confirmed 2026-10-25: human peak ~1000 deg/s - keep'
    'driver.reactionDelay_s',    0.04, 'ledger confirmed 2026-10-25: keep'
}];
spec.entries = E;

%% Solve constraints (from dev_mr002f_corner, not on the scored car) -------------------------------------------------
% The r77 front / r78 rear corners were solved by tests/dev/dev_mr002f_corner.m (archived in Step 2; not in the
% Step 3 snapshot). Every constraint the scored car still CARRIES is an entry above (chassis.*, design.*,
% steering.rackXRange_mm, ...). The constraints the solve set on its own copy of the car are NOT on the scored car
% and could not be recovered here: their values are UNKNOWN (NOTES.md). buildCar does not build this block into the
% car; it is part of the spec (and its hash) so the gap stays visible until Step 4 recovers the values from
% archive/ and the run records (plan: constraints are spec data on car.chassis, one evaluator for solve and re-check).
spec.solveConstraints = struct( ...
    'status', 'unknown - dev_mr002f_corner.m archived; values to be recovered from archive/ in Step 4', ...
    'entries', {cell(0, 3)}, ...
    'unknownKeys', {{ ...
        'design.wheelRateTarget_Npmm',        'rankedParams: actuation stage designs the motion ratio for these wheel rates (5 Nov, MR002F)'; ...
        'chassis.actuationBoxRear_mm',        'rankedParams: rear rocker / damper box (the front box is on the car)'; ...
        'chassis.actuationPointZFront_mm',    'rankedParams: actuation Z band from tube lines (removed by applyFundamentals)'; ...
        'chassis.actuationPointZRear_mm',     'rankedParams: actuation Z band from tube lines (removed by applyFundamentals)'; ...
        'chassis.actuationKeepOutFront',      'rankedParams/evaluateActuationR: lever cap, keep-out boxes, rack cylinder'; ...
        'chassis.actuationKeepOutRear',       'rankedParams/evaluateActuationR: lever cap, keep-out boxes'; ...
        'chassis.lowerMfFloorLineFront_mm',   'rankedParams: FLFAI on its post above the lower FBHS rail (removed by applyFundamentals)'; ...
        'chassis.cornerBoxFront_mm',          'carMR002 per-point frame boxes (removed by applyFundamentals before the solve)'; ...
        'chassis.cornerBoxRear_mm',           'carMR002 per-point boxes incl. the half-shaft straddle +-60 mm (removed by applyFundamentals)'; ...
        'chassis.toeLinkPostRear',            'rankedParams/evaluateCornerR: rear toe-link post on the lower rail (5 Nov, MR002F review)'; ...
        'chassis.hoopCouplingFront',          'rankedParams/evaluateCornerR: MR006 hoop coupling'; ...
        'chassis.hoopCouplingRear',           'rankedParams/evaluateCornerR: MR006 hoop coupling'; ...
        'chassis.rearLegBendFront_mm',        'rankedParams: cranked front rear-leg offset at lock (README: r77 legs straight -> 0?)'; ...
        'design.maxToeLinkRatio',             'rankedParams: toe-link load cap (removed by applyFundamentals)'; ...
        'design.toeLinkCap',                  'rankedParams: buckling-derived toe-link cap (removed by applyFundamentals)'; ...
        'pickup tab window [17.1 23] mm',     'MR002F CAD README: hole centre to host tube surface (MM-5 head R 11.1 + 6 mm weld toe)'; ...
        'env MR002F_HOSTS / solve tolerances', 'host-tab toggle (plan: MR002F_HOSTS) and the per-stage ranked tolerances (plan: env-var tolerances)'}}, ...
    'references', struct( ...
        'path',   {'reports/MR002F/hosts_front_v3.csv', 'reports/MR002F/hosts_rear_v3.csv'}, ...
        'sha256', {'320d5a6e9c0e10738c4acdb9f3e6d61863d85154fecc83cbafba4de1dc8266d1', ...
                   '57e1fa010685502dda7ee3b9f70cf160e9d952520a30adf6aaa54f8c90c6da75'}, ...
        'note',   {'host tubes [x1 y1 z1 x2 y2 z2 r] mm; ''v3'' matches act75v3 but the reader (r77 solve?) is not verifiable here', ...
                   'host tubes [x1 y1 z1 x2 y2 z2 r] mm; ''v3'' matches act65v3 but the reader (r78 solve?) is not verifiable here'}));
end
