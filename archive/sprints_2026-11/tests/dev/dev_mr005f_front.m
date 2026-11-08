% dev_mr005f_front (4 Nov 2026, MR005-F clean sprint): front corner re-solve on the MR005 stations (R1 = design A
% stations, kept: station moves were worth <= 2.7 pts, ~2 sigma) with the kinematic bands ranked AHEAD of roll camber
% and held (car.design.bandsFirst, opt/ranked/rankedTargets.m). Design A held roll camber first and let the roll centre
% drift to 169 mm (band 25-50, opt/kinematicTargets.m); here the bands lead and roll camber is minimised in what is left.
% Bump steer stays first and held (0.08 deg RMS, carMR004). All MR005 stage-2 packaging constraints stay in the solve.
% env MR005F_SEED = generic | car (MR004 trayC front) | mr005 (design A front), MR005F_NSTARTS (default 10).
% Writes reports/MR005F/solve_front_<seed>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR005F'); if ~isfolder(out), mkdir(out); end
o4 = fullfile(root, 'reports', 'MR004'); o5 = fullfile(root, 'reports', 'MR005');
axle = 'front'; seedName = getenv('MR005F_SEED'); if isempty(seedName), seedName = 'generic'; end
ns = str2double(getenv('MR005F_NSTARTS')); if isnan(ns), ns = 10; end
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
car = carMR005(struct('geometry', false, 'frame', false, 'layoutPath', mr005fLayout())); Ly = load(mr005fLayout());
F4 = load(fullfile(o4, 'solve_front_car_trayC.mat')); R4 = load(fullfile(o5, 'solve_rear_MR004.mat'));
car.geometry.hpFront = F4.hp; car.geometry.hpRear = R4.hp;
if strcmp(seedName, 'mr005'), F5 = load(fullfile(o5, 'solve_front_car.mat')); car.geometry.hpFront = F5.hp; end
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
car.design.bandsFirst = {'front'};
seed = 'car'; if strcmp(seedName, 'generic'), seed = 'generic'; end
fprintf('MR005-F front solve, seed %s, nStarts %d, wheelbase %.1f, %s\n', seedName, ns, 1000 * car.geometry.wheelbase_m, datestr(now));
vf = fullfile(tempdir, sprintf('mr005f_front_%s.txt', seedName));
exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf); ft = actuationFrameTubes(FM, axle);
ak = getfield_or(car.chassis, 'actuationKeepOutFront', struct());
ak.frameTubes = ft; ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm;
ak.hostClearance = 5; car.chassis.actuationKeepOutFront = ak;
T = rankedTargets(car, ''); disp({T.front.corner.metric; T.front.corner.hold});
rp = rankedParams(car, axle); hp0 = car.geometry.hpFront;
c0 = hpToCorner(hp0, rp, axle); [d0, g0] = evaluateCornerR(c0, rp);
t0 = tic;
[hp, RR] = optimizeCornerRanked(car, axle, struct('seed', seed, 'nStarts', ns, 'stages', 'both', 'rng', 11, 'progress', prog, 'targets', T));
c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp);
fprintf('FRONT done in %.0f s: feasible %d gMax %.3g\n', toc(t0), RR.feasible, RR.gMax);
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
save(fullfile(out, sprintf('solve_front_%s.mat', seedName)), 'hp', 'RR', 'd0', 'd1', 'g1', 'da1', 'axle', 'seedName', 'ns');
fprintf('S2F DONE %s\n', datestr(now));

function ft = actuationFrameTubes(FM, axle)
% = dev_mr005_stage2's set: frame tubes near this axle (left side + laterals), actuation laterals and engine excluded
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V;
nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :);
if strcmp(axle, 'front'), near = min(A(:, 1), B(:, 1)) < V.FH_X + 150; else, near = max(A(:, 1), B(:, 1)) > V.MH_X - 150; end
side = max(A(:, 2), B(:, 2)) > -30;
k = ~skip & near & side; rT = 31.75 / 2;
ft = [A(k, :), B(k, :), repmat(rT, nnz(k), 1)];
end
