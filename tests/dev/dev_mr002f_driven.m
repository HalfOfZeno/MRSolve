% dev_mr002f_driven (5 Nov 2026, team: "you need to consider steering in scoring as ultimately this car needs to be driven
% by a human driver"). The QSS point mass cannot see toe, Ackermann, bump / roll steer or the steering ratio, so a corner
% pair is also driven on the 7-DOF two-track model (lapsim/transient: preview driver 0.25 s, 40 ms reaction lag, handwheel
% rate limit 1000 deg/s, the corner's own steering kinematics) and checked with opt/transientGate against MR002E:
%   slalom max speed at the D.12.2.2 spacing, step-steer yaw overshoot / settling, trail-braking entry (spin, late margin).
% DRIVEN POINTS: the autocross and endurance times (the steering-limited events) are the QSS times x this car's
% transient-to-QSS autocross ratio / MR002E's ratio, then fsScore2027. MR002E's driven score = its QSS score by
% construction; a car the human-driver model drives slower than the point mass predicts loses points, one it drives
% better gains them. Accel (straight) and skidpad (steady state) stay QSS.
% env MR002F_FRONT, MR002F_REAR = solve files in reports/MR002F, or MR002F_FRONT = MR002E for the reference.
% Writes reports/MR002F/driven_<front>__<rear>.mat (or driven_MR002E.mat).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F');
fF = getenv('MR002F_FRONT'); fR = getenv('MR002F_REAR'); isRef = strcmpi(fF, 'MR002E');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
t0 = tic;
if isRef
    car = car0; tag = 'MR002E';
    [P, T, A] = mr005fScore(car);                                   % MR002E's own best bars (365.63 at ClA 5.45)
else
    F = load(fullfile(out, fF), 'hp'); R = load(fullfile(out, fR), 'hp');
    c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
    car = matchSprings(mr005fSetFront(car0, F.hp, R.hp), [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm]);
    [~, nf] = fileparts(fF); [~, nr] = fileparts(fR); tag = sprintf('%s__%s', nf, nr);
    sc = fullfile(out, sprintf('score_%s.mat', tag));
    if isfile(sc), S = load(sc); P = S.P; T = S.T; A = S.A; else, [P, T, A] = mr005fScore(car); end
end
% the car exactly as mr005fScore drives it (rigid compliance, redline 14400, full aero), at its own QSS-best bars
c = car; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c = aeroConfig(c, 'full'); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c.setup.arbFront_NmPerDeg = A(1); c.setup.arbRear_NmPerDeg = A(2);
q = runEvent(c, 'Autocross', struct('progress', @(f, m) [])); tq = q.res.lap_time;
o = runEvent(c, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); t7 = o.res.lap_time;
ratio = t7 / tq;
fprintf('%s: QSS %.2f pts, autocross QSS %.3f s, 7-DOF %.3f s (ratio %.4f), %.0f s\n', tag, P, tq, t7, ratio, toc(t0));
G = struct('ok', true, 'why', 'reference', 'T', []); Pd = P; perD = [];
if isRef
    cRef = c; save(fullfile(out, 'driven_MR002E.mat'), 'P', 'T', 'A', 'tq', 't7', 'ratio', 'cRef');
else
    rf = fullfile(out, 'driven_MR002E.mat');
    if isfile(rf)
        Rf = load(rf);
        [G.ok, G.why, G.T] = transientGate(Rf.cRef, c);
        J = load(fullfile(root, 'reports', 'MR003', 'stage1j.mat'), 'Tmin');
        Td = T; Td(3) = T(3) * ratio / Rf.ratio; Td(4) = T(4) * ratio / Rf.ratio;
        [Pd, perD] = fsScore2027(Td, J.Tmin);
        fprintf('DRIVEN %s: %.2f pts (QSS %.2f; MR002E QSS = driven %.2f); gate ok %d: %s\n', tag, Pd, P, Rf.P, G.ok, G.why);
    else
        fprintf('no driven_MR002E.mat yet: gate / driven points computed later from this file\n');
    end
    save(fullfile(out, sprintf('driven_%s.mat', tag)), 'P', 'T', 'A', 'tq', 't7', 'ratio', 'G', 'Pd', 'perD', 'c');
end
fprintf('DRIVEN DONE %s (%.0f s)\n', tag, toc(t0));
