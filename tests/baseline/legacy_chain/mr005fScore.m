function [P, T, A, per, info] = mr005fScore(car)
%MR005FSCORE (5 Nov 2026, MR005-F) FS 2027 points of a car with its anti-roll bars treated as what they are - a SETUP
% choice the team makes per car: the better of two bar searches, both scored on the same calibrated QSS (FS D 9.1.1, full
% aero, FSG26 Tmin, MR003 course ensemble).
%   'coarse' = mr005Score's own (bestArbMMM coarse grid at the lowest / highest calibration speed)
%   'fine'   = bestArbMMM defaults (fine grid, compass refine)
% Why (s1check, 5 Nov 00:58): at the ClA 5.45 aero target design A's stations scored 355.17 on the coarse bars and 305.82
% on the fine ones - the two searches maximise the yaw-moment-diagram trimmed limit, not points, and near the
% stability-bound regime the MMM-calibrated QSS swings by tens of points with the bars (handoff 6.3: MR002E 207 pts).
% A design decision must not hinge on which search stalled where, so every MR005-F decision from here uses the best of both.
%   info.coarse / info.fine: [P T A] of each
[Pc, Tc, Ac, perc] = mr005Score(car);
L = load(fullfile(suiteRoot(), 'reports', 'MR003', 'stage1i_surface.mat'));
J = load(fullfile(suiteRoot(), 'reports', 'MR003', 'stage1j.mat'), 'Tmin');
c = car; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
cf = aeroConfig(c, 'full'); if isfield(cf, 'derived'), cf = rmfield(cf, 'derived'); end
if isfield(cf.sim, 'ayScale'), cf.sim = rmfield(cf.sim, 'ayScale'); end
cf.transient.mmmDiff = false; cf.transient.trimRobust = false; cf.transient.trimMethod = 'scan'; cf.transient.ssMex = false;   % 15 Nov 2026: frozen chain = free-rolling MMM (predates mmdDiffYawMoment)
cf = bestArbMMM(cf); Af = [cf.setup.arbFront_NmPerDeg cf.setup.arbRear_NmPerDeg];
cf.sim.ayScale = ayCalibration(cf, L.Vc, @mmdOneSided); [~, in2] = eventPoints('points', cf, L.ctx); Tf = in2.times;
[Pf, perf] = fsScore2027(Tf, J.Tmin);
info = struct('coarse', struct('P', Pc, 'T', Tc, 'A', Ac), 'fine', struct('P', Pf, 'T', Tf, 'A', Af));
if Pf > Pc, P = Pf; T = Tf; A = Af; per = perf; info.used = 'fine'; else, P = Pc; T = Tc; A = Ac; per = perc; info.used = 'coarse'; end
end
