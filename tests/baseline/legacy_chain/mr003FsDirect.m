function [P, T, A, per] = mr003FsDirect(car, cfg, ctx, Vc, Tmin, cop)
%MR003FSDIRECT FS 2027 dynamic points of a car, simulated directly (3 Nov 2026): aero config cfg, own best ARB pair
% (bestArbMMM), QSS lateral limit calibrated to the MMM at speeds Vc, event times on ctx (6-course ensemble), scored with
% fsScore2027 against Tmin. Returns points, times [accel skid AX end], ARB [F R], per-event points.
% cop (optional): full-aero CoP front share (default: aeroConfig's neutral target = static front fraction)
if nargin >= 6 && ~isempty(cop), c = aeroConfig(car, cfg, struct('cop', cop)); else, c = aeroConfig(car, cfg); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
if isfield(c.sim, 'ayScale'), c.sim = rmfield(c.sim, 'ayScale'); end
c.transient.mmmDiff = false; c.transient.trimRobust = false; c.transient.trimMethod = 'scan'; c.transient.ssMex = false;   % 15 Nov 2026: frozen chain = free-rolling MMM (predates mmdDiffYawMoment)
c = bestArbMMM(c, [], [], unique(Vc([1 end])), struct('coarse', true)); A = [c.setup.arbFront_NmPerDeg, c.setup.arbRear_NmPerDeg];
c.sim.ayScale = ayCalibration(c, Vc, @mmdOneSided);
[~, info] = eventPoints('points', c, ctx); T = info.times;
[P, per] = fsScore2027(T, Tmin);
end
