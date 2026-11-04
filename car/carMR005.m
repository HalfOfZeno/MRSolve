function car = carMR005(opts)
%CARMR005 The MR005 iteration (4 Nov 2026): the last optimisation sprint before CAD, Formula Student 2027 rules ONLY
% (user, 4 Nov: "Only follow FS regulations, not FSAE"). carMR004's mechanisms - actuation hung on tubes with the 40 deg
% transmission-angle floor, the FLFAI post, the pedal tray, posts to the upper FBHS, diff carriers into nodes, the MM-5 tab
% window, the built-up unsprung model - on the MR005 stations (reports/MR005/MR005_layout.mat), with MR005's designed
% geometry (MR005_geometry.mat) and frame members (MR005_frame.mat) when they exist.
%   car = carMR005()                      car = carMR005(struct('geometry', false, 'frame', false))
%   opts.layoutPath  station file (default reports/MR005/MR005_layout.mat)
%   opts.variant     carMR004 variant (default 'tray': the MR004 frame pick)
%   opts.geometry / opts.frame / opts.unsprung / opts.rearDamper / opts.boxes   as carMR004
% WHAT CHANGES FROM MR004 (each with its reason):
%  1. stations re-solved with the WHEELBASE FREE (MR003 held 1550) on a surface whose box covers the MR005 mass and
%     free-free stiffness range (MR004: 331 kg / 4066 N m/deg, outside the MR003 surface box) - tests/dev/dev_mr005_stage1*.m
%  2. car.rules.ruleset = 'FS2027': frame / cockpit checks against FS 2027 T 3 / T 4 (rules/*.m)
%  3. spec-sheet inputs confirmed or corrected (MR005 spec audit, see reports/MR005/MR005_spec_audit.md)
if nargin < 1 || isempty(opts), opts = struct(); end
root = fileparts(fileparts(mfilename('fullpath'))); out = fullfile(root, 'reports', 'MR005');
lp = getfield_or(opts, 'layoutPath', fullfile(out, 'MR005_layout.mat'));
if ~isfile(lp), error('carMR005:layout', 'Run MR005 step 1 first (tests/dev/dev_mr005_stage1.m).'); end
o4 = struct('geometry', false, 'frame', false, 'layoutPath', lp, 'variant', getfield_or(opts, 'variant', 'tray'), ...
    'unsprung', getfield_or(opts, 'unsprung', true), 'rearDamper', getfield_or(opts, 'rearDamper', 'rail'));
if isfield(opts, 'boxes'), o4.boxes = opts.boxes; end
car = carMR004(o4);
Lc = load(lp, 'car');   % MR005-F: the tracks the station search chose travel with the layout (design A layout: 1250 / 1210 as before)
if isfield(Lc, 'car') && isfield(Lc.car.geometry, 'trackFront_m'), car.geometry.trackFront_m = Lc.car.geometry.trackFront_m; car.geometry.trackRear_m = Lc.car.geometry.trackRear_m; end
car.meta.name = 'MR005'; car.meta.iteration = 'MR005';
car.rules.ruleset = 'FS2027';
% ---- geometry ----
gf = fullfile(out, 'MR005_geometry.mat');
if getfield_or(opts, 'geometry', true) && isfile(gf)
    G = load(gf); car.geometry.hpFront = G.hpFront; car.geometry.hpRear = G.hpRear;
    car.meta.hardpointSet = getfield_or(G, 'label', 'MR005 designed geometry');
    car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
end
% ---- frame members (stage 3: opt/optimizeFrameMembers on the exported MR005 frame): tube mass change + stiffness ----
ff = fullfile(out, 'MR005_frame.mat');
if getfield_or(opts, 'frame', true) && isfile(ff)
    Fr = load(ff, 'frame'); i = find(contains({car.mass.components.name}, 'Chassis frame'), 1);
    if ~isempty(i), car.mass.components(i).mass_kg = car.mass.components(i).mass_kg + Fr.frame.dMass_kg; end
    car.chassis.torsionalStiffness_NmPerDeg = Fr.frame.K_NmPerDeg; car.meta.frameSet = Fr.frame.label;
    car = carRederiveTotals(car);
end
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end
