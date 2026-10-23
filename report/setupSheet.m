function out = setupSheet(car, file, opts)
%SETUPSHEET The track-side / build setup sheet (14 Oct 2026): every number
% a mechanic sets or a supplier needs, from the car as it stands -
% springs (catalogue rate and part step, preload at ride, motion and wheel
% rate), anti-roll bars (the roll stiffness each gives and the solid-bar
% diameter that gives it for the arm / motion ratio / length in car.setup.arb*), dampers (clicks,
% lengths at ride, stroke used), alignment and ride heights, brakes,
% driveline (sprockets, chain, diff), aero (wing angle), tyre pressures
% (declared). Written as an .xlsx with one sheet per group and a .md copy.
%
%   out = setupSheet(car)                 -> reports/setup_<date>.xlsx
%   out = setupSheet(car, file)
%   out = setupSheet(car, file, opts)     opts.driveline (drivelineSpec),
%                                         opts.steering (steeringSystem)
%   out.file, out.md, out.sheets (struct of tables)
if nargin < 3, opts = struct(); end
car = carDerive(car); d = car.derived; s = car.setup; g = 9.81;
if nargin < 2 || isempty(file), file = fullfile(suiteRoot(), 'reports', ['setup_' char(datetime('now', 'Format', 'yyyy-MM-dd_HHmm')) '.xlsx']); end
if ~isempty(fileparts(file)) && ~isfolder(fileparts(file)), mkdir(fileparts(file)); end
lbin = 0.175127;                                                 % N/mm per lb/in
P = massProperties(car);
mU = car.mass.unsprungPerCorner_kg;
cornerSprung = [car.mass.total_kg * car.mass.frontFraction / 2 - mU, car.mass.total_kg * (1 - car.mass.frontFraction) / 2 - mU] * g;   % N at each corner, front / rear
MR = abs([d.motionRatioFront, d.motionRatioRear]);
rate = [s.springRateFront_Npmm, s.springRateRear_Npmm];
catalog = car.setup.springCatalog_lbin;
step = arrayfun(@(k) catalog(find(abs(catalog * lbin - k) == min(abs(catalog * lbin - k)), 1)), rate);
springForce = cornerSprung ./ MR;                                 % the spring carries the corner load through the motion ratio
compression = springForce ./ rate;
% dampers at ride
iF = findClosestIndex(d.sweepFront.wheelTravel, 0); iR = findClosestIndex(d.sweepRear.wheelTravel, 0);
dampRide = [d.sweepFront.damperLength(iF), d.sweepRear.damperLength(iR)];
% anti-roll bars: a solid steel U-bar. Body roll phi twists the bar by
% theta = (track * MR / arm) * phi (MR = drop-link travel per wheel travel),
% so K_roll = K_t (track MR / arm)^2 with K_t = G J / L; the wheel-level
% number the setup holds is K_roll in N m/deg.
arb = struct('arm_mm', getfield_or(s, 'arbArm_mm', 100), 'barLength_mm', getfield_or(s, 'arbBarLength_mm', 500), 'motionRatio', getfield_or(s, 'arbMotionRatio', 1.0), 'G_MPa', 80e3);
track = 1000 * [car.geometry.trackFront_m, car.geometry.trackRear_m];
Kw = [s.arbFront_NmPerDeg, s.arbRear_NmPerDeg];                   % N m/deg at the wheels (roll stiffness)
Kt = Kw * 180 / pi * 1e3 ./ ((track * arb.motionRatio / arb.arm_mm).^2);   % N mm/rad torsional stiffness of the bar
J = Kt * arb.barLength_mm / arb.G_MPa;                            % mm^4
dia = (32 * J / pi).^0.25;                                        % solid bar diameter
dia(Kw <= 0) = 0;
sheets.Springs = table({'front'; 'rear'}, rate(:), step(:), (step(:) * lbin), MR(:), [d.wheelRateFront_Npmm; d.wheelRateRear_Npmm], [d.rideFreqFront_Hz; d.rideFreqRear_Hz], cornerSprung(:), springForce(:), compression(:), dampRide(:), ...
    'VariableNames', {'Axle', 'Rate_Npmm', 'Catalogue_lbin', 'CatalogueRate_Npmm', 'MotionRatio', 'WheelRate_Npmm', 'RideFreq_Hz', 'SprungCornerLoad_N', 'SpringForceAtRide_N', 'CompressionAtRide_mm', 'DamperLengthAtRide_mm'});
sheets.AntiRollBars = table({'front'; 'rear'}, Kw(:), Kt(:) / 1e3, dia(:), repmat(arb.arm_mm, 2, 1), repmat(arb.motionRatio, 2, 1), track(:), repmat(arb.barLength_mm, 2, 1), [d.KphiFront_NmPerDeg; d.KphiRear_NmPerDeg], [100 * d.LLTD_front; 100 * (1 - d.LLTD_front)], ...
    'VariableNames', {'Axle', 'K_at_wheels_NmPerDeg', 'BarTorsion_NmPerRad', 'SolidBarDiameter_mm', 'Arm_mm', 'LinkMotionRatio', 'Track_mm', 'BarLength_mm', 'TotalRollStiffness_NmPerDeg', 'RollShare_pct'});
sheets.Dampers = table({'front'; 'rear'}, repmat({s.damper.model}, 2, 1), repmat(s.damper.LSClicksFromClosed, 2, 1), repmat(s.damper.HSTurnsFromOpen, 2, 1), dampRide(:), ...
    [d.strokeFront.usableBumpMm; d.strokeRear.usableBumpMm], [d.strokeFront.usableDroopMm; d.strokeRear.usableDroopMm], repmat(s.damper.stroke_mm, 2, 1), ...
    'VariableNames', {'Axle', 'Damper', 'LS_clicks_from_closed', 'HS_turns_from_open', 'LengthAtRide_mm', 'UsableBump_mm', 'UsableDroop_mm', 'Stroke_mm'});
ap = car.aero;
sheets.Alignment = table({'front'; 'rear'}, [s.staticCamberFront_deg; s.staticCamberRear_deg], [s.staticToeFront_deg; s.staticToeRear_deg], ...
    [interpAt(d.sweepFront, 'casterDeg'); interpAt(d.sweepRear, 'casterDeg')], [interpAt(d.sweepFront, 'kpiDeg'); interpAt(d.sweepRear, 'kpiDeg')], ...
    [getfield_or(ap, 'rideHeightFront_mm', NaN); getfield_or(ap, 'rideHeightRear_mm', NaN)], [1000 * d.rcHeightFront_m; 1000 * d.rcHeightRear_m], ...
    'VariableNames', {'Axle', 'StaticCamber_deg', 'StaticToe_deg_perWheel_toeOutPos', 'Caster_deg', 'KPI_deg', 'RideHeight_mm', 'RollCentre_mm'});
b = car.brakes;
sheets.Brakes = table({'brake bias front'; 'balance bar front share'; 'master cylinder bore (in)'; 'pedal ratio'; 'pad mu'; 'rotor diameter (in)'}, ...
    {sprintf('%.3f', s.brakeBiasFront); sprintf('%.3f', ternary(isempty(b.balanceBarFront), s.brakeBiasFront, b.balanceBarFront)); sprintf('%.3f', b.MCBore_in); sprintf('%.2f', b.pedalRatio); sprintf('%.2f', b.padMu); sprintf('%.2f', b.rotorDiam_in)}, ...
    'VariableNames', {'Item', 'Value'});
D = getfield_or(opts, 'driveline', []); if isempty(D), D = drivelineSpec(car); end
sheets.Driveline = table({'front sprocket teeth'; 'rear sprocket teeth'; 'final drive'; 'chain'; 'chain links'; 'centre distance (mm)'; 'differential'; 'torque bias ratio'}, ...
    {num2str(D.chain.frontTeeth); num2str(D.chain.rearTeeth); sprintf('%.3f', D.finalDriveFromTeeth); sprintf('%.3f mm pitch', D.chain.pitch_mm); num2str(D.chain.links); sprintf('%.1f', D.chain.centre_mm); D.diff.type; sprintf('%.1f', D.diff.torqueBiasRatio)}, ...
    'VariableNames', {'Item', 'Value'});
rw = getfield_or(ap, 'rearWing', struct('angle_deg', NaN));
[ClA, CdA, cop] = aeroMap(ap, getfield_or(ap, 'rideHeightFront_mm', 35), getfield_or(ap, 'rideHeightRear_mm', 45));
sheets.Aero = table({'rear wing angle (deg)'; 'ClA at static ride (m^2)'; 'CdA (m^2)'; 'centre of pressure, front share'; 'ride height front / rear (mm)'}, ...
    {sprintf('%.1f', getfield_or(rw, 'angle_deg', NaN)); sprintf('%.3f', ClA); sprintf('%.3f', CdA); sprintf('%.3f', cop); sprintf('%.0f / %.0f', getfield_or(ap, 'rideHeightFront_mm', NaN), getfield_or(ap, 'rideHeightRear_mm', NaN))}, ...
    'VariableNames', {'Item', 'Value'});
sheets.Tyres = table({'pressure front (bar)'; 'pressure rear (bar)'; 'tyre'}, {sprintf('%.2f', getfield_or(car.tires, 'pressureFront_bar', NaN)); sprintf('%.2f', getfield_or(car.tires, 'pressureRear_bar', NaN)); sprintf('%.0f mm OD, %.0f mm wide (PLACEHOLDER)', 2000 * car.geometry.wheelRadius_m, 1000 * car.geometry.tireSectionWidth_m)}, ...
    'VariableNames', {'Item', 'Value'});
sheets.Notes = table({'car'; 'written'; 'mass model'; 'ARB sizing'; 'spring preload'}, ...
    {getfield_or(car.meta, 'name', 'car'); char(datetime('now')); sprintf('%.0f kg total, %.1f %% front, CG %.0f mm (%d PLACEHOLDER rows)', P.total_kg, 100 * P.frontFraction, P.cg_mm(3), P.placeholderRows); ...
     'solid steel U-bar, K_roll = G J / L (track x MR / arm)^2 - PLACEHOLDER arm / motion ratio / length in car.setup.arb*; a hollow bar needs its own J'; ...
     'spring force at ride = sprung corner load / motion ratio; compression = force / rate; set the preload collar so the ride height holds'}, 'VariableNames', {'Item', 'Value'});
if isfile(file), delete(file); end
fn = fieldnames(sheets);
for k = 1:numel(fn), writetable(sheets.(fn{k}), file, 'Sheet', fn{k}); end
% markdown copy
md = strrep(file, '.xlsx', '.md'); L = {sprintf('# Setup sheet - %s', getfield_or(car.meta, 'name', 'car')); sprintf('%s', char(datetime('now'))); ''};
for k = 1:numel(fn)
    T = sheets.(fn{k}); L{end+1} = ['## ' fn{k}]; L{end+1} = ''; %#ok<AGROW>
    L{end+1} = ['| ' strjoin(T.Properties.VariableNames, ' | ') ' |']; L{end+1} = ['|' repmat('---|', 1, width(T))]; %#ok<AGROW>
    for i = 1:height(T)
        cells = cell(1, width(T));
        for j = 1:width(T), v = T{i, j}; if iscell(v), v = v{1}; end; if isnumeric(v), cells{j} = sprintf('%.4g', v); else, cells{j} = char(v); end, end
        L{end+1} = ['| ' strjoin(cells, ' | ') ' |']; %#ok<AGROW>
    end
    L{end+1} = ''; %#ok<AGROW>
end
fid = fopen(md, 'w'); fprintf(fid, '%s\n', L{:}); fclose(fid);
out = struct('file', file, 'md', md, 'sheets', sheets);
end

function v = interpAt(sw, f)
ok = sw.converged & isfinite(sw.wheelTravel);
v = interp1(sw.wheelTravel(ok), sw.(f)(ok), 0, 'linear', 'extrap');
end

function r = suiteRoot()
r = fileparts(fileparts(mfilename('fullpath')));
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
