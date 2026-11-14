function out = maneuverLaunch(car, opts)
%MANEUVERLAUNCH The Acceleration event (FS Rules 2027 D 5) on the 7-DOF model:
% a standing start, flat out, 75 m timed from the moment the car's front
% crosses the start line (staged 0.30 m behind it, D 5.2.3) (8 Nov 2026).
%
% CONTRACT
%   out = maneuverLaunch(car)            out = maneuverLaunch(car, opts)
%   car  : car struct; car.powertrain.control (ecuParams.m) switches traction / launch control on; absent = the
%          driver alone (feeds the throttle in from 60 %, the suite's slip limiter)
%   opts.length_m (75, D 5.1.1), opts.staging_m (0.30, D 5.2.3), opts.tEnd (8 s), opts.useMex (true),
%   opts.dt (0.002), opts.log_dt (0.002), opts.veh (reuse a built vehicle)
%   out.time_s       timed 75 m [s] (NaN if the car did not finish within tEnd)
%   out.tStart_s     when the front crossed the line [s] (the car's travel = staging)
%   out.drivenSlip   1 x n mean slip of the driven wheels;  out.meanDrivenSlip, out.peakDrivenSlip (after the start)
%   out.tcCutMean    mean realised ignition cut (0 with TC off);  out.res = the maneuverSim log
% The CG travel equals the front's travel, so the overhang does not enter.
if nargin < 2 || isempty(opts), opts = struct(); end
Lacc = getfield_or(opts, 'length_m', 75); st = getfield_or(opts, 'staging_m', 0.30);
man = struct('name', sprintf('Acceleration %g m (D 5)', Lacc), 'V0', 0.05, 'tEnd', getfield_or(opts, 'tEnd', 8), ...
    'steerFcn', @(t) 0, 'speedFcn', @(t, s) 80, 'stopWhen', @(t, x, o, s) x(1) >= Lacc + st + 0.05);
mo = struct('useMex', getfield_or(opts, 'useMex', true), 'dt', getfield_or(opts, 'dt', 0.002), 'log_dt', getfield_or(opts, 'log_dt', 0.002));
if isfield(opts, 'veh'), mo.veh = opts.veh; end
res = maneuverSim(car, man, mo);
X = res.X; t = res.t;
out.tStart_s = crossTime(t, X, st);
tEnd = crossTime(t, X, st + Lacc);
out.time_s = tEnd - out.tStart_s;
if res.M.driveRear, iD = 3:4; else, iD = 1:2; end
out.drivenSlip = mean(res.kappa(iD, :), 1);
after = t >= out.tStart_s | isnan(out.tStart_s);
out.meanDrivenSlip = mean(out.drivenSlip(after));
out.peakDrivenSlip = max(out.drivenSlip(after));
if isfield(res, 'tcCut'), out.tcCutMean = mean(res.tcCut(after), 'omitnan'); else, out.tcCutMean = 0; end
out.res = res;
end

function tc = crossTime(t, X, x0)
i = find(X >= x0, 1);
if isempty(i), tc = NaN; return; end
if i == 1, tc = t(1); return; end
tc = t(i-1) + (x0 - X(i-1)) * (t(i) - t(i-1)) / max(X(i) - X(i-1), eps);
end
