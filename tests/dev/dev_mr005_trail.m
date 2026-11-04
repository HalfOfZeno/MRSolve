% dev_mr005_trail (4 Nov 2026): the MR005 front with its trail fixed (user, 4 Nov: "reduce the trail without influencing the
% rest of the geometry"). Both outer ball joints move 37 mm REARWARD relative to the wheel centre - a parallel side-view
% shift of the steering axis: caster, KPI and scrub unchanged, trail 57.2 -> 20.2 mm (= R tan(caster) 24.2 + the axis now
% 4 mm behind the spindle at hub height). Wishbone inboard pickups and both ball joints are HELD; only the tie rod (outer +
% inner, i.e. the steering arm and the rack end) and the actuation are re-solved: bump steer and Ackermann, with the tie-rod
% outer point back inside the rim envelope (it sat 20 mm outside when moved with the ball joints), the 40 deg transmission
% angle and the 15 mm frame-tube clearance. Writes reports/MR005/solve_front_trail.mat and scores the car with it.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 trail fix start %s\n', datestr(now));
car = carMR005(struct('frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
hp = car.geometry.hpFront; dx = 37;
hp.upper.ballJoint0 = hp.upper.ballJoint0 + [dx 0 0]; hp.lower.ballJoint0 = hp.lower.ballJoint0 + [dx 0 0]; hp.tie.outer0 = hp.tie.outer0 + [dx 0 0];
car.geometry.hpFront = hp; if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
vf = fullfile(tempdir, 'mr005_trail_vars.txt'); exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V; nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :); k = ~skip & min(A(:, 1), B(:, 1)) < V.FH_X + 150 & max(A(:, 2), B(:, 2)) > -30;
ak = car.chassis.actuationKeepOutFront; ak.frameTubes = [A(k, :), B(k, :), repmat(31.75 / 2, nnz(k), 1)];
ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm; ak.hostClearance = 5;
car.chassis.actuationKeepOutFront = ak;
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
fx = {'upper.bj', 'upper.mf', 'upper.mr', 'lower.bj', 'lower.mf', 'lower.mr'};
[hpT, RR] = optimizeCornerRanked(car, 'front', struct('seed', 'car', 'nStarts', 6, 'stages', 'both', 'rng', 11, 'fixed', {fx}, 'progress', prog));
rp = rankedParams(car, 'front'); c1 = hpToCorner(hpT, rp, 'front'); [d1, g1] = evaluateCornerR(c1, rp); [da1, ga1] = evaluateActuationR(c1, rp);
fprintf('TRAIL FIX: feasible %d gMax %.3g | trail %.1f caster %.2f kpi %.2f scrub %.1f RC %.1f rollC %.3f bump %.3f anti %.1f ackermann %.1f outer lock %.2f toeLink %.2f\n', ...
    RR.feasible, max([g1(:); ga1(:)]), d1.trail, d1.caster, d1.kpi, d1.scrub, d1.rcHeight, d1.rollCamber, d1.bumpSteer, d1.anti, d1.ackermann, d1.outerLock, d1.toeLinkRatio);
fprintf('  actuation MR %.3f prog %.3f, transmission angle %.1f, tube clearance g %.1f\n', da1.motionRatio, da1.progression, getfield_or(da1, 'transmissionAngleMin_deg', NaN), getfield_or(da1, 'tubeClearanceG', NaN));
save(fullfile(out, 'solve_front_trail.mat'), 'hpT', 'RR', 'd1', 'g1', 'da1', 'dx');
c5 = carMR005(); c5.geometry.hpFront = hpT; c5.geometry.wheelbaseBallJoint_mm = c5.geometry.hpRear.lower.ballJoint0(1) - hpT.lower.ballJoint0(1);
if isfield(c5, 'derived'), c5 = rmfield(c5, 'derived'); end
[Pt, Tt, At, pert] = mr005Score(c5);
fprintf('MR005 with the trail fix (frame as sized): %.2f FS points %s times %s bars %s (MR005 336.12)\n', Pt, mat2str(pert, 4), mat2str(Tt, 5), mat2str(round(At)));
save(fullfile(out, 'solve_front_trail.mat'), 'Pt', 'Tt', 'At', 'pert', '-append');
fprintf('TRAIL DONE %s\n', datestr(now));
