function [T, V] = designVariables(car, opts)
%DESIGNVARIABLES The catalogue of everything the suite can optimize on a
% car (24 Oct 2026) - the design-variable list optimizeEverything.m works
% through, grouped by the stage that moves it. One place to answer "what
% can the suite design for me, within what bounds, and by which method".
%
%   [T, V] = designVariables(car)
%   [T, V] = designVariables(car, opts)      opts.aeroBox / opts.LD / opts.CdA_body
%                                            (the aero box, aeroRuleBox.m)
%   T   table: name, group, path, lo, hi, value, units, tag, method, stage, note
%   V   the same as a struct array (V(k).path is a cellstr of registry
%       paths; a struct path such as 'geometry.hpFront' stands for the
%       whole corner)
%   method  'stage'  the variable is moved by its own optimizer (listed in
%                    .stage): geometry (optimizeCorner), mass
%                    (optimizeMassLayout), setup (optimizeSetup), dampers
%                    (tuneDampers), driveline (optimizeDriveline)
%           'direct' moved by a whole-car stage of its own on the robust
%                    points objective or its own physics: aero (stageAero),
%                    steering (stageSteering), brakes (stageBrakes)
%           'info'   catalogued, not moved (no stage yet, or a derived
%                    scalar the component table owns)
%   Groups: geometry, aero, mass, setup, dampers, driveline, brakes,
%   steering, chassis (torsional stiffness vs mass), structure (the link /
%   tab / upright / steering stiffnesses behind the derived compliance)
%
% Bounds come from car/carRegistry.m (lo / hi) - the ONE place parameter
% ranges live - except the aero lift area (capped by what the T.7 box can
% physically deliver, aeroRuleBox.m) and the rack travel (0.9-1.5 handwheel
% turns, FSAE practice / Smith ch. 3). Every path resolves with
% util/getNested.m on the car.
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2 || isempty(opts), opts = struct(); end
R = carRegistry();
V = struct('name', {}, 'group', {}, 'path', {}, 'lo', {}, 'hi', {}, 'value', {}, 'units', {}, 'tag', {}, 'method', {}, 'stage', {}, 'note', {});
    function add(name, group, path, lo, hi, units, tag, method, stage, note)
        if ischar(path), path = {path}; end
        val = NaN;
        if isscalar(path)
            v = getNested(car, path{1}, NaN);
            if isnumeric(v) && isscalar(v), val = double(v); elseif islogical(v) && isscalar(v), val = double(v); end
        end
        V(end+1) = struct('name', name, 'group', group, 'path', {path}, 'lo', lo, 'hi', hi, 'value', val, ...
            'units', units, 'tag', tag, 'method', method, 'stage', stage, 'note', note);
    end
    function addReg(name, group, path, method, stage, note, lo, hi)
        j = find(R.path == string(path), 1);
        if isempty(j), units = ''; tag = ''; l = NaN; h = NaN;
        else, units = char(R.units(j)); tag = char(R.tag(j)); l = R.lo(j); h = R.hi(j); end
        if nargin >= 7 && ~isempty(lo), l = lo; end
        if nargin >= 8 && ~isempty(hi), h = hi; end
        add(name, group, path, l, h, units, tag, method, stage, note);
    end
% ---- geometry: the two corners (hardpoints + axis tilts) -------------------
add('Front corner hardpoints', 'geometry', 'geometry.hpFront', NaN, NaN, 'mm', 'REAL', 'stage', 'optimizeCorner', ...
    'every linkage point but the wheel centre (wheelbase / track are FIXED); PSO box +-30 mm (tie rod +-120) or the ranked lexicographic design from a generic seed');
add('Rear corner hardpoints', 'geometry', 'geometry.hpRear', NaN, NaN, 'mm', 'REAL', 'stage', 'optimizeCorner', 'as the front; opts.fixed takes hardpoint names (''tie.inner0'', ''rear:lower.axisPoint'', ...)');
% ---- aero ------------------------------------------------------------------
box = aeroRuleBox(car, opts);
A = getfield_or(car.aero, 'A', 1);
addReg('Lift area ClA', 'aero', 'aero.CL', 'direct', 'stageAero', sprintf('ClA = CL x A (A = %.2f m^2); upper bound = what the T.7 box can deliver (front %.2f + rear %.2f + floor %.2f); CdA follows as %.2f + ClA / %.1f', A, box.front, box.rear, box.floor, box.CdA_body, box.LD), box.ClA_min / A, box.ClA_max / A);
addReg('Drag area CdA', 'aero', 'aero.CD', 'info', 'stageAero', 'not free: CdA = CdA_body + ClA / LD (hold ''aero.CD'' to keep the car''s drag instead)');
addReg('Centre of pressure, front share', 'aero', 'aero.CoP_front_frac', 'direct', 'stageAero', 'the aero balance; compare with the static mass balance (designAero: points-best / speed-neutral / mass balance)');
if isfield(car.aero, 'rearWing') && isstruct(car.aero.rearWing)
    addReg('Rear wing angle', 'aero', 'aero.rearWing.angle_deg', 'direct', 'stageAero', 'linear ClA / CdA / CoP deltas about ref_deg (aeroMap); collinear with ClA while the map is flat');
end
addReg('Static ride height, front', 'aero', 'aero.rideHeightFront_mm', 'direct', 'stageAero', 'only matters through a real ride-height map (car.aero.map); no effect on the flat default');
addReg('Static ride height, rear', 'aero', 'aero.rideHeightRear_mm', 'direct', 'stageAero', 'as the front');
% ---- mass (car statics: weight bias, CG height, yaw inertia) ---------------
if getfield_or(car.mass, 'useComponents', false) && exist('layoutEnvelope', 'file') == 2
    C = car.mass.components; L = layoutEnvelope(car);
    for k = 1:numel(L)
        r = find(strncmpi({C.name}, L(k).name, numel(L(k).name)), 1);
        if isempty(r), continue, end
        for cc = {'x', 'y', 'z'}
            b = L(k).(cc{1});
            if numel(b) == 2 && b(2) > b(1)
                add(sprintf('%s %s position', C(r).name, cc{1}), 'mass', sprintf('mass.components(%d).%s_mm', r, cc{1}), b(1), b(2), 'mm', 'PLACEHOLDER', ...
                    'stage', 'optimizeMassLayout', L(k).why);
            end
        end
    end
    addReg('Static front weight fraction', 'mass', 'mass.frontFraction', 'info', 'optimizeMassLayout', 'DERIVED from the component positions above (the layout stage moves it)');
    addReg('CG height', 'mass', 'mass.cgHeight_m', 'info', 'optimizeMassLayout', 'DERIVED from the layout; lower is always faster, the tilt test caps it (IN.11.2.2)');
    addReg('Yaw inertia Izz', 'mass', 'mass.Izz_kgm2', 'info', 'optimizeMassLayout', 'DERIVED from the layout; priced at opts.wIzz points per kg m^2 (the QSS cannot see it)');
else
    addReg('Static front weight fraction', 'mass', 'mass.frontFraction', 'info', '', 'component table off: a typed scalar - switch mass.useComponents on to design the layout');
    addReg('CG height', 'mass', 'mass.cgHeight_m', 'info', '', 'component table off: a typed scalar (a bound is not a design)');
end
% ---- setup (what the team adjusts at the track) ----------------------------
setupVars = {'setup.springRateFront_Npmm', 'Spring rate, front'; 'setup.springRateRear_Npmm', 'Spring rate, rear'; ...
    'setup.arbFront_NmPerDeg', 'Anti-roll bar, front'; 'setup.arbRear_NmPerDeg', 'Anti-roll bar, rear'; ...
    'setup.brakeBiasFront', 'Brake bias, front'; 'setup.staticCamberFront_deg', 'Static camber, front'; 'setup.staticCamberRear_deg', 'Static camber, rear'};
for k = 1:size(setupVars, 1)
    addReg(setupVars{k, 2}, 'setup', setupVars{k, 1}, 'stage', 'optimizeSetup', 'event points over the four events, rules as a hard constraint, stability re-check');
end
addReg('Static toe, front', 'setup', 'setup.staticToeFront_deg', 'info', 'optimizeSetup', 'optional: add to opts.setup.vars (acts on the transient model)');
addReg('Static toe, rear', 'setup', 'setup.staticToeRear_deg', 'info', 'optimizeSetup', 'optional: add to opts.setup.vars');
addReg('Differential torque bias ratio', 'setup', 'powertrain.driveline.diff_torque_bias_ratio', 'info', 'optimizeSetup', 'optional: add to opts.setup.vars');
addReg('LSD drive ramp', 'setup', 'powertrain.driveline.lsd.rampDrive_deg', 'info', 'optimizeSetup', 'clutch-pack diff: add to opts.setup.vars; snap to Drexler ramp sets', 30, 80);
addReg('LSD coast ramp', 'setup', 'powertrain.driveline.lsd.rampCoast_deg', 'info', 'optimizeSetup', 'clutch-pack diff: add to opts.setup.vars; snap to Drexler ramp sets', 30, 80);
addReg('LSD preload', 'setup', 'powertrain.driveline.lsd.preload_Nm', 'info', 'optimizeSetup', 'clutch-pack diff: add to opts.setup.vars; set by spring stack (measure breakaway)', 0, 170);
if isfield(car, 'powertrain') && isfield(car.powertrain, 'control') && isfield(car.powertrain.control, 'slipTarget')   % TC configured
    addReg('TC slip target', 'setup', 'powertrain.control.slipTarget', 'info', 'optimizeSetup', 'with traction control on (car.powertrain.control); scored on the QSS tractionUtil ''physics'' model', 0.08, 0.13);
end
if isfield(car, 'tires') && isfield(car.tires, 'pressure_kPa')   % a set hot pressure (MF 6.1 terms active)
    addReg('Tyre hot pressure', 'setup', 'tires.pressure_kPa', 'info', 'tyreRobustness', 'choose by worst-case points over the physical tyre box (sweep 69:7:97 kPa)', 69, 97);
end
% ---- dampers ---------------------------------------------------------------
addReg('Damper low-speed clicks', 'dampers', 'setup.damper.LSClicksFromClosed', 'stage', 'tuneDampers', 'real detents; scored on the transient slalom / step steer / trail-brake (the QSS cannot see damping)');
addReg('Damper high-speed turns', 'dampers', 'setup.damper.HSTurnsFromOpen', 'stage', 'tuneDampers', 'real detents');
% ---- driveline -------------------------------------------------------------
addReg('Front sprocket teeth', 'driveline', 'powertrain.driveline.frontSprocketTeeth', 'stage', 'optimizeDriveline', 'integer; with the rear teeth = the chain final drive on the event points');
addReg('Rear sprocket teeth', 'driveline', 'powertrain.driveline.rearSprocketTeeth', 'stage', 'optimizeDriveline', 'integer; chain link count / centre distance follow');
% ---- brakes ----------------------------------------------------------------
addReg('Master cylinder bore', 'brakes', 'brakes.MCBore_in', 'direct', 'stageBrakes', 'scanned over the common bores on the T.3.1.2.c lock margin and the lock pedal force; no lap-time effect', [], []);
addReg('Pedal ratio', 'brakes', 'brakes.pedalRatio', 'direct', 'stageBrakes', 'scanned 4-6 with the bore');
addReg('Rotor diameter', 'brakes', 'brakes.rotorDiam_in', 'info', 'stageBrakes', 'catalogued, not moved: a rotor change is a packaging / thermal decision (Wilwood mounting table 8-11 in)');
% ---- steering --------------------------------------------------------------
mmPerTurn = getfield_or(car.steering, 'rackMmPerTurn', 87.88);
addReg('Rack travel, lock to lock', 'steering', 'steering.rackTravel_mm', 'direct', 'stageSteering', ...
    sprintf('0.9-1.5 handwheel turns x %.2f mm/turn; the smallest travel that reaches the D.11.1.1.d hairpin within the effort cap (a design preference the QSS cannot see)', mmPerTurn), 0.9 * mmPerTurn, 1.5 * mmPerTurn);
% ---- chassis (when the torsional-stiffness field exists) -------------------
% ---- chassis + structure: the deformation parameters (24 Oct 2026) ------------
j = find(R.path == "chassis.torsionalStiffness_NmPerDeg", 1);
if isempty(j), lo = 500; hi = 5000; else, lo = R.lo(j); hi = R.hi(j); end
addReg('Chassis torsional stiffness', 'chassis', 'chassis.torsionalStiffness_NmPerDeg', 'direct', 'stageChassis', ...
    'swept on the robust points with its mass (chassis.massPerStiffness_kgPerNmDeg) charged to the frame; vd/chassisComplianceLLTD.m sets the LLTD and the per-axle roll it buys; the knee is reported', lo, hi);
addReg('Frame mass per stiffness', 'chassis', 'chassis.massPerStiffness_kgPerNmDeg', 'info', '', 'the price of stiffness (PLACEHOLDER until the frame is weighed at two designs)');
addReg('Steering system stiffness', 'structure', 'steering.stiffness_NmPerDeg', 'info', 'linkCompliance', 'compliant steering (Guiggiani 6.18): the loaded outer wheel steers less - understeer; measure on the car, then size the column / rack mounts');
addReg('Pickup tab stiffness', 'structure', 'structure.compliance.pickupStiffness_Npmm', 'info', 'linkCompliance', 'usually the softest item in the link chain - the main source of deflection steer; sweep it with marginalReturns to size the tabs');
addReg('Rod-end stiffness', 'structure', 'structure.compliance.rodEndStiffness_Npmm', 'info', 'linkCompliance', 'two per link in series with the tube');
addReg('Upright stiffness', 'structure', 'structure.compliance.uprightStiffness_Npmm', 'info', 'linkCompliance', 'per ball joint');
% ---- table -----------------------------------------------------------------
n = numel(V);
pathStr = cell(n, 1);
for k = 1:n, pathStr{k} = strjoin(V(k).path, ', '); end
T = table(string({V.name}'), string({V.group}'), string(pathStr), [V.lo]', [V.hi]', [V.value]', string({V.units}'), string({V.tag}'), ...
    string({V.method}'), string({V.stage}'), string({V.note}'), ...
    'VariableNames', {'name', 'group', 'path', 'lo', 'hi', 'value', 'units', 'tag', 'method', 'stage', 'note'});
end
