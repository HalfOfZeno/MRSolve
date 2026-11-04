% dev_mr005_variantB (4 Nov 2026): MR005-B - MR004's front WISHBONES and tie rod on the MR005 stations (they scored +1.5 pts
% before the frame / +0.5 with it on the MR005 frame context, with Ackermann +100 % vs -14 %, trail 47 vs 57 mm, front roll
% centre 119 vs 169 mm), made feasible on the MR005 frame:
%  1. hairpin lock: the 1595 mm wheelbase needs 0.62 deg more outer lock than MR004's steering gives at 1.2 turns
%     (FS D 5 hairpin, rules/hairpinSteerNeed) - the smallest rack travel that meets it (wishbones and steering arm unchanged)
%  2. actuation re-solved (rocker, pushrod, damper) with the wishbones held: 40 deg transmission angle, 15 mm frame-tube
%     clearance on the MR005 frame (the MR004 rockers sit 21 mm off the MR005 tube lines)
% Then its frame by the MR005 method (stage3ctx context, <= 6 sizes) and the direct score, against MR005 (A) at 337.58.
% Writes reports/MR005/variantB.mat (+ solve_front_B.mat).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o4 = fullfile(root, 'reports', 'MR004');
fprintf('MR005-B start %s\n', datestr(now));
car = carMR005(struct('geometry', false, 'frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
F4 = load(fullfile(o4, 'solve_front_car_trayC.mat')); RA = load(fullfile(out, 'solve_rear_car.mat'));
car.geometry.hpFront = F4.hp; car.geometry.hpRear = RA.hp;
car.geometry.wheelbaseBallJoint_mm = RA.hp.lower.ballJoint0(1) - F4.hp.lower.ballJoint0(1);
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
% 1. rack travel for the hairpin lock
rt0 = car.steering.rackTravel_mm; rtB = rt0;
for rt = rt0:0.5:rt0 + 15
    car.steering.rackTravel_mm = rt; if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
    rp = rankedParams(car, 'front'); [d, g] = evaluateCornerR(hpToCorner(F4.hp, rp, 'front'), rp);
    if max(g) <= 1e-3, rtB = rt; break, end
end
fprintf('rack travel %.1f -> %.1f mm (%.3f turns lock to lock): corner gMax %.3g, outer lock %.2f deg (need %.2f)\n', rt0, rtB, rtB / 87.88, max(g), d.outerLock, rp.hairpinOuterSteer);
% 2. actuation with the wishbones held, on the MR005 frame
vf = fullfile(tempdir, 'mr005_B_vars.txt'); exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V; nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :); k = ~skip & min(A(:, 1), B(:, 1)) < V.FH_X + 150 & max(A(:, 2), B(:, 2)) > -30;
ak = car.chassis.actuationKeepOutFront; ak.frameTubes = [A(k, :), B(k, :), repmat(31.75 / 2, nnz(k), 1)];
ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm; ak.hostClearance = 5;
car.chassis.actuationKeepOutFront = ak;
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
[hp, RR] = optimizeCornerRanked(car, 'front', struct('seed', 'car', 'nStarts', 12, 'stages', 'actuation', 'rng', 11, 'progress', prog));
rp = rankedParams(car, 'front'); c1 = hpToCorner(hp, rp, 'front'); [d1, g1] = evaluateCornerR(c1, rp); [da1, ga1] = evaluateActuationR(c1, rp);
fprintf('MR005-B front: feasible %d gMax %.3g | actuation MR %.3f prog %.3f, transmission angle %.1f, tube clearance g %.1f\n', RR.feasible, max([g1(:); ga1(:)]), da1.motionRatio, da1.progression, ...
    getfield_or(da1, 'transmissionAngleMin_deg', NaN), getfield_or(da1, 'tubeClearanceG', NaN));
fprintf('  bump %.3f rollC %.3f RC %.1f caster %.2f kpi %.2f scrub %.1f trail %.1f anti %.1f ackermann %.1f outer lock %.2f\n', d1.bumpSteer, d1.rollCamber, d1.rcHeight, d1.caster, d1.kpi, d1.scrub, d1.trail, d1.anti, d1.ackermann, d1.outerLock);
seed = 'B'; ns = 12; save(fullfile(out, 'solve_front_B.mat'), 'hp', 'RR', 'd1', 'g1', 'da1', 'seed', 'ns', 'rtB');
% 3. its frame and score (same context as the MR005 pick)
X0 = load(fullfile(out, 'stage3ctx.mat')); ctxF = X0.ctxF;
cB = mr005SetGeo(car, hp, RA.hp); vfB = fullfile(out, 'variantB_variables.txt'); exportFrameVariables(cB, Ly.S, Ly.B, vfB);
pGeo = mr005Score(cB);
[Rb, cBF, Pb] = mr005Frame(cB, vfB, struct('score', @mr005Score, 'structure', ctxF.structure, 'FS', ctxF.FS, 'ppk', ctxF.ppk, 'ppK', ctxF.ppK));
fprintf('MR005-B: geometry %.2f, with its frame %.2f FS points (%.2f kg tubes, K %.0f, stuck %d) | MR005 (A): 346.94 / 337.58\n', pGeo, Pb, Rb.mass_kg, Rb.Kcar_NmPerDeg, numel(Rb.stuck));
save(fullfile(out, 'variantB.mat'), 'hp', 'd1', 'da1', 'rtB', 'pGeo', 'Pb', 'Rb', 'RR');
fprintf('VARIANT B DONE %s\n', datestr(now));
