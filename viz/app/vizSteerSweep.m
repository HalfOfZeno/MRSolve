function H = vizSteerSweep(ax, car, opts)
%VIZSTEERSWEEP The steering chart: inner and outer wheel steer angle vs
% rack travel (the full closed-loop solve of both front corners,
% kinematics/metrics/computeAckermannSweep.m), the ideal Ackermann inner
% angle for the achieved outer angle (dashed), the outer-wheel angle the
% D.11.1.1.d hairpin needs (rules/hairpinSteerNeed.m) as a line, the
% percent Ackermann at full lock against its target band, and the bump
% steer at full lock as the subtitle.
%
%   H = vizSteerSweep(ax, car)
%   H = vizSteerSweep(ax, car, opts)    opts.rackTravelMm (default the car's)
if nargin < 3 || isempty(opts), opts = struct(); end
c = vizColors();
vp = carToVp(car);
[hpF, ~] = carHardpoints(car);
hpR = mirrorHardpoints(hpF);
dL = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
half = getfield_or(opts, 'rackTravelMm', car.steering.rackTravel_mm) / 2;
rack = linspace(-half, half, 41);
r = computeAckermannSweep(hpF, hpR, dL, dR, vp, rack);
T = kinematicTargets('front', vp);
ok = r.converged;
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
vizBand(ax, [T.maxSteerOuterMin_deg, 90], 'y', c.ok);
plot(ax, rack(ok), r.outerDeg(ok), '-', 'Color', c.front, 'LineWidth', 2, 'DisplayName', 'outer wheel');
plot(ax, rack(ok), r.innerDeg(ok), '-', 'Color', c.rear, 'LineWidth', 2, 'DisplayName', 'inner wheel');
plot(ax, rack(ok), r.idealInnerFromOuter(ok), '--', 'Color', c.neutral, 'LineWidth', 1.4, 'DisplayName', 'inner at 100 % Ackermann');
yline(ax, T.maxSteerOuterMin_deg, ':', 'Color', c.ok, 'LineWidth', 1.2, 'Label', sprintf('hairpin needs outer >= %.1f deg (D.11.1.1.d)', T.maxSteerOuterMin_deg), 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
xline(ax, 0, ':', 'Color', c.neutral, 'HandleVisibility', 'off');
if any(~ok), plot(ax, rack(~ok), zeros(1, nnz(~ok)), 'x', 'Color', c.warn, 'DisplayName', 'no solution (lock-out)'); end
xlabel(ax, 'rack travel [mm]  (+ = left turn)'); ylabel(ax, 'road wheel steer [deg]');
legend(ax, 'Location', 'northwest');
iL = find(ok, 1, 'last'); iF = find(ok, 1, 'first');
pct = r.pctAckermann([iF iL]);
ttl = sprintf('Steering: outer %.1f deg at full lock (%.0f mm rack), Ackermann %.0f %% (target %g-%g %%)', ...
    max(r.outerDeg([iF iL])), 2 * half, mean(pct), T.ackermannPct_fullLock);
title(ax, ttl, 'FontWeight', 'normal');
d = getfield_or(car, 'derived', struct());
bs = NaN;
if isfield(d, 'sweepFront'), bs = worstSlope(d.sweepFront.wheelTravel, d.sweepFront.toeDeg, 25); end
subtitle(ax, sprintf('pivot track %.0f mm (kingpin ground points), wheelbase %.0f mm; bump steer %.3f deg/mm (|x| < %g)', r.pivotTrackMm, vp.wheelbase, bs, T.bumpSteerMax_degPerMm), 'FontSize', 8);
ylim(ax, [0, max([r.innerDeg(ok), r.idealInnerFromOuter(ok), T.maxSteerOuterMin_deg + 2]) * 1.08]);
H = struct('ax', ax, 'sweep', r);
end

function bs = worstSlope(x, y, rangeMm)
ok = isfinite(x) & isfinite(y) & abs(x) <= rangeMm;
x = x(ok); y = y(ok);
if numel(x) < 3, bs = NaN; return, end
[x, o] = sort(x); y = y(o);
sl = (y(3:end) - y(1:end-2)) ./ (x(3:end) - x(1:end-2));
[~, i] = max(abs(sl)); bs = sl(i);
end
