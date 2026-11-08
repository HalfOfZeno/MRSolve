function car = carMR003(opts)
%CARMR003 The MR003 iteration (2 Nov 2026): MR002E's confirmed inputs (the
% MR001 ledger, CAD masses, Drexler LSD, CBR600RR, Hoosier R35B 13 in) on the
% frame STATIONS chosen by MR003 step 1 (opt/optimizeFrameLayout.m ->
% reports/MR003/MR003_layout.mat), with tab-aware pickup boxes on the hoop /
% USIS / base nodes (chassis/frameCornerBoxes.m), the toe-link load priced
% inside the ranked solver, rigid links for ranking, and traction + launch
% control on. Loads the MR003 designed geometry (reports/MR003/
% MR003_geometry.mat: hpFront, hpRear, label) when it exists.
%   car = carMR003()                      car = carMR003(struct('geometry', false))
%   opts.boxes    options for frameCornerBoxes (tab band, base zone)
if nargin < 1 || isempty(opts), opts = struct(); end
root = fileparts(fileparts(mfilename('fullpath'))); out = fullfile(root, 'reports', 'MR003');
Lf = fullfile(out, getfield_or(opts, 'layout', 'MR003_layout.mat'));   % a variant layout file can be named (stage-1 sensitivity runs)
Lf = getfield_or(opts, 'layoutPath', Lf);                            % MR005 (4 Nov 2026): a layout outside reports/MR003 (full path)
if ~isfile(Lf), error('carMR003:layout', 'Run MR003 step 1 first (tests/dev/dev_mr003_stage1.m, then save MR003_layout.mat).'); end
D = load(Lf);
car = D.car; S = D.S;
car.meta.name = 'MR003'; car.meta.iteration = 'MR003';
car.structure.compliance.model = 'rigid';                     % rank geometry rigid (MR002E lesson); check 'derived' after
car.powertrain.control = [];                                  % design runs: ideal slip (u = 1), the suite's established assumption; TC/LC is a calibration hook
car.powertrain.engine.redline_rpm = 14400;                   % limiter at the end of the measured dyno curve (no extrapolated torque)
% toe / tie-link load cap from SimSuite's own structure data (no hand number):
% link tube car.structure.compliance.linkTube_mm (5/8 x 0.049 in 4130), 4130
% E / yield and the safety factor / buckling K of structureDefaults, against the
% axle's peak tyre Fy over structure/loadCases
st = getfield_or(car, 'structure', structureDefaults()); lt = car.structure.compliance.linkTube_mm;
D0 = lt(1); d0 = D0 - 2 * lt(2);
LC = loadCases(car); fyF = 0; fyR = 0;
for k = 1:numel(LC)
    cc = LC(k).corners; fyF = max([fyF, abs(cc.FL(2)), abs(cc.FR(2))]); fyR = max([fyR, abs(cc.RL(2)), abs(cc.RR(2))]);
end
car.design.toeLinkCap = struct('E', st.material.E_MPa, 'I', pi / 64 * (D0^4 - d0^4), 'A', pi / 4 * (D0^2 - d0^2), ...
    'Sy', st.material.yield_MPa, 'SF', st.safetyFactor, 'K', st.bucklingK, 'FyMax_N', [fyF fyR]);
[bF, bR, info] = frameCornerBoxes(S, getfield_or(opts, 'boxes', struct()));
car.chassis.cornerBoxFront_mm = bF; car.chassis.cornerBoxRear_mm = bR; car.chassis.boxInfo = rmfield(info, 'tabOf');
car.chassis.frontHoopHalfWidth_mm = S.fh.y; car.chassis.mainHoopHalfWidth_mm = S.mh.y;
car.chassis.sideHalfWidth_mm = S.fh.y; car.chassis.sideHalfWidthRear_mm = S.mh.y;
car.chassis.pickupStandoff_mm = S.tubeR + info.tab;
car.chassis.sisBand_mm = info.usis; car.chassis.hoopBaseBand_mm = [S.fh.baseZ, S.fh.baseZ + info.baseZone];
car.chassis.halfShaftZ_mm = 255.8;
car.steering.rackXRange_mm = info.rack; car.steering.rackAheadOfFrontHoop = true;
% front rocker / damper live on laterals in the front-bulkhead bay (MR002E macro topology: OPT_FRONT_ROCKER_LAT), so their
% X stays between the bulkhead and the Front Hoop with the 15 mm part-to-tube clearance (MR002 CAD iteration);
% the T.1.2 template sweep through that bay is checked on the result (rules/cockpitTemplates.m, stage 3)
% front rocker / damper X: inside the bulkhead bay AND ahead of the T.1.2 / FS T 4.2.1 internal-cross-section sweep, which
% starts 100 mm behind the pedal face (Percy toe point, rules/cockpitTemplates.m) - stage 3 (3 Nov) found the solved damper
% over the driver's legs (T.1.2 room -73 mm). Margin: TTX25 body radius 24.6 (team STEP) + 15 mm team clearance.
xT12 = S.driver.toe(1) + 100 - 24.6 - 15;
car.chassis.actuationBoxFront_mm = [S.bh.x + S.tubeR + 15, min(S.fh.x - S.tubeR - 15, xT12); NaN NaN; NaN NaN];
% 4 Nov 2026 (v2 export): with Z free the rocker pivot went to Z 412 and the damper eye to Z 322, 266 / 129 mm from the
% laterals the MR002E macro hangs them on. v2c held each point BELOW its tube at the tab window from the tube surface
% (buildTolerance().tab = [16 23] mm) measured at the point's own X along the sloped FBHS (rankedActuationVariables
% .pivotLine / .damperLine) - with the rocker on the lower FBHS that gave ~450 mm levers. v3 (user 4 Nov: bulkhead forward
% + rack above the pedal box): pivot AND damper eye hang under the UPPER FBHS (macro OPT_FRONT_ROCKER_UP), rocker levers
% <= 100 mm, clear of the pedal box envelope and the rack by the 15 mm team clearance.
%   lever cap 100 mm: published FSAE rocker 65 / 50 mm arms (ICMIME 2019 AM-1, Rm 1.3); the TTX25 57 mm stroke at the
%   <= 70 deg rocker sweep (evaluateActuationR) needs >= 57 / (2 sin 35 deg) = 50 mm on the damper arm, so 100 mm is about
%   2x the kinematic minimum - a compact, stiff rocker that still leaves the solver room
tabW = buildTolerance().tab; off = -(S.tubeR + fliplr(tabW));
upLine = [S.bh.x, S.bh.z1, S.fh.x, 412];   % FUP_Z 412 (cad/exportFrameVariables.m)
car.chassis.actuationPointZFront_mm = struct('pivot', off, 'pivotLine', upLine, 'damperChassis', off, 'damperLine', upLine);
ko = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'rackR', 11.25);   % Narrco collar R11.25
if isfield(S, 'pedalEnvMC'), ko.keepOutBoxes = {S.pedalEnvMC, S.pedalEnvPedal}; elseif isfield(S, 'pedalEnv'), ko.keepOutBoxes = {S.pedalEnv}; end
car.chassis.actuationKeepOutFront = ko;
car.chassis.actuationKeepOutRear = struct('rockerLeverMax', 100);
car.design.apexAngleRange_deg = [55 78];
% Ohlins TTX25: lengths / stroke stay the data-sheet values in carDefault (200 / 57 / 143, user 3 Nov 2026); the team STEP
% (Ohlins_TTX25_Shock_50mm.STEP) supplies the packaging envelope below
car.setup.damper.envelope = struct('bodyR_mm', 24.6, 'eyeBolt_mm', 10, 'widthAcross_mm', 54.7, 'reservoirR_mm', 62.2, ...
    'source', 'Ohlins_TTX25_Shock_50mm.STEP (body R 24.6, piggyback reservoir to R 62 from the axis)');
gf = fullfile(out, 'MR003_geometry.mat');
if getfield_or(opts, 'geometry', true) && isfile(gf)
    G = load(gf); car.geometry.hpFront = G.hpFront; car.geometry.hpRear = G.hpRear;
    car.meta.hardpointSet = getfield_or(G, 'label', 'MR003 designed geometry');
else
    car.meta.hardpointSet = 'MR003 seed: MR002E geometry moved with the stations';
end
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
% brakes (4 Nov 2026, team pedal box supplier drawings, cad/parts/PedalBox_*.png): floor-mount 3-pedal box, 240 W x 330 D
% (MC tip to pad) x 230 H; brake pedal 188 mm pivot-to-pad / 43 mm pivot-to-pushrod; brake MCs 0.75 in + 0.75 in on a
% balance bar (FSAE T.3.1.3 two circuits), clutch MC 0.625 in. Calipers Wilwood GP200 (cad/parts/Wilwood_GP200.stp).
car.brakes.pedalRatio = 188 / 43;   % REAL (supplier drawing), 4.37 - inside Smith's 3:1-5:1 racing range (Tune to Win)
car.brakes.MCBore_in = 0.75;        % REAL, both brake circuits (equal bores -> bias set by the balance bar)
car.brakes.MCBore_clutch_in = 0.625;  % REAL (not used by the lap sim)
car.brakes.pedalBox_mm = struct('width', 240, 'depth', 330, 'height', 230, 'mcHousingHeight', 112, 'pivotToPad', 188, 'pivotToPushrod', 43);
car = carRederiveTotals(car);
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end
