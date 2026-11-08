% dev_mr005_stage2 (4 Nov 2026): MR005 STEP 2 - one ranked corner solve on the MR005 stations with EVERY packaging
% constraint inside the solve (MR004 added the frame-tube clearance in a second, actuation-only pass):
%   transmission angle >= 40 deg over the travel (Norton), pushrod / damper body / rocker tips 15 mm clear of every frame
%   tube near the axle (5 mm from their own host tube), the FLFAI post, the pedal tray, bump steer first, the real spring
%   catalogue (DBB2.25 250..750 lb/in: the actuation stage sets the motion ratio for the LIGHTEST purchasable spring).
% Seeds: 'car' = MR004's clearance-checked corners (solve_*_C), the rear moved with the wheelbase; 'generic' = from the
% car's dimensions only. env MR005_AXLE = front | rear, MR005_SEED = car | generic, MR005_NSTARTS (default 10).
% Writes reports/MR005/solve_<axle>_<seed>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o4 = fullfile(root, 'reports', 'MR004');
axle = getenv('MR005_AXLE'); seed = getenv('MR005_SEED');
ns = str2double(getenv('MR005_NSTARTS')); if isnan(ns), ns = 10; end
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
car = carMR005(struct('geometry', false, 'frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
F4 = load(fullfile(o4, 'solve_front_car_trayC.mat')); R4 = load(fullfile(o4, 'solve_rear_carC.mat'));
dL = 1000 * car.geometry.wheelbase_m - 1550;                               % MR004 ran on the MR003 1550 wheelbase
car.geometry.hpFront = F4.hp; car.geometry.hpRear = translateCorner(R4.hp, dL);
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
fprintf('MR005 %s solve, seed %s, nStarts %d, wheelbase %.1f (rear seed moved %+.1f mm), %s\n', axle, seed, ns, 1000 * car.geometry.wheelbase_m, dL, datestr(now));
% frame tubes near the actuation, from the frame the seed geometry exports (stations decide the rails; pickups move the
% posts by a few mm - stage 3 re-checks the clearance on the final export)
vf = fullfile(tempdir, sprintf('mr005_s2_%s_%s.txt', axle, seed));
exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf); ft = actuationFrameTubes(FM, axle);
akn = 'actuationKeepOutFront'; if strcmp(axle, 'rear'), akn = 'actuationKeepOutRear'; end
ak = getfield_or(car.chassis, akn, struct());
ak.frameTubes = ft; ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm;
ak.hostClearance = 5; car.chassis.(akn) = ak;
fprintf('%d frame tubes in the clearance set; spring catalogue %s lb/in\n', size(ft, 1), mat2str(car.setup.springCatalog_lbin));
T = rankedTargets(car); disp({T.(axle).corner.metric; T.(axle).corner.hold});
rp = rankedParams(car, axle);
if strcmp(axle, 'front'), hp0 = car.geometry.hpFront; else, hp0 = car.geometry.hpRear; end
c0 = hpToCorner(hp0, rp, axle); [d0, g0] = evaluateCornerR(c0, rp);
t0 = tic;
[hp, RR] = optimizeCornerRanked(car, axle, struct('seed', seed, 'nStarts', ns, 'stages', 'both', 'rng', 11, 'progress', prog));
c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp);
fprintf('%s done in %.0f s: feasible %d gMax %.3g\n', upper(axle), toc(t0), RR.feasible, RR.gMax);
disp(RR.cornerStages); if isfield(RR, 'actuationStages'), disp(RR.actuationStages); end
fn = fieldnames(d1);
for k = 1:numel(fn)
    if isnumeric(d1.(fn{k})) && isscalar(d1.(fn{k})), fprintf('%-18s seed %10.4f  solved %10.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k})); end
end
da1 = struct();
if isfield(c1, 'rocker')
    [da1, ga] = evaluateActuationR(c1, rp);
    fprintf('actuation: MR %.3f prog %.3f, transmission angle min %.1f deg, tube clearance g %.1f mm, max g %.3g\n', da1.motionRatio, da1.progression, ...
        getfield_or(da1, 'transmissionAngleMin_deg', NaN), getfield_or(da1, 'tubeClearanceG', NaN), max(ga));
end
save(fullfile(out, sprintf('solve_%s_%s.mat', axle, seed)), 'hp', 'RR', 'd0', 'd1', 'g1', 'da1', 'axle', 'seed', 'ns');
fprintf('S2 DONE %s\n', datestr(now));

function hp = translateCorner(hp, dx)
% = chassis/frameLayoutApply's: every point of the corner moves dx in X (directions / unit axes do not)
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

function ft = actuationFrameTubes(FM, axle)
% = dev_mr004_stage2b_nodes' set: frame tubes near this axle (left side + laterals), the actuation laterals / bridge and
% the engine excluded (they follow the solve), at the largest tier-1 radius the member optimiser may pick
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V;
nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :);
if strcmp(axle, 'front'), near = min(A(:, 1), B(:, 1)) < V.FH_X + 150; else, near = max(A(:, 1), B(:, 1)) > V.MH_X - 150; end
side = max(A(:, 2), B(:, 2)) > -30;
k = ~skip & near & side; rT = 31.75 / 2;
ft = [A(k, :), B(k, :), repmat(rT, nnz(k), 1)];
end
