function out = maneuverRoughRoad(car, opts)
%MANEUVERROUGHROAD Straight constant-speed run of the 36-state transient model
% over a random ISO 8608 road (plus optional kerbs): the dynamic wheel-load
% fluctuation per corner and the mean-grip cost of it (8 Nov 2026).
%
% CONTRACT
%   out = maneuverRoughRoad(car)          out = maneuverRoughRoad(car, opts)
%   opts.V_mps       speed (default 15)          opts.distance_m  run length (default 300)
%   opts.road        roadProfilePSD options WITHOUT track_m (the car's mean track is used); default class A mid,
%                    Phi0 = 1e-6 m^3 (ASSUMPTION, see roadProfilePSD.m)
%   opts.tSettle     s ignored at the start (default 1.0: the initial tyre deflection on a non-zero profile)
%   opts.useMex      default false (a MEX built before the road tables were added cannot take them)
%   out.ratio (1 x 4)          RMS(Fz,dyn / Fz,stat) per corner, FL FR RL RR (roadHoldingMetrics.m)
%   out.quarterCar (1 x 4)     the analytic two-mass result for each corner (quarterCarRoadHolding.m), the
%                              cross-check: the full car should be within ~15 % on a smooth road (roll / pitch
%                              coupling, the tyre-model load path and finite run length make up the rest)
%   out.gripFactor (1 x 4)     mean peak-grip factor from the load fluctuation (roadGripFactor.m)
%   out.metrics, out.road, out.res
% The 36-state model is switched on here (car.transient.unsprungDof = true); the tracks are blended linearly across
% the car's width, so with unequal front / rear tracks the rear wheels read a blend (an approximation).
if nargin < 2 || isempty(opts), opts = struct(); end
V = getfield_or(opts, 'V_mps', 15); D = getfield_or(opts, 'distance_m', 300);
tSettle = getfield_or(opts, 'tSettle', 1.0);
c = car; c.transient = getfield_or(car, 'transient', struct()); c.transient.unsprungDof = true;
if isfield(c.transient, 'roadPSD'), c.transient = rmfield(c.transient, 'roadPSD'); end
veh = build_vehicle(c);
M0 = transientBuildModel(c, veh);
ro = getfield_or(opts, 'road', struct());
ro.track_m = 0.5 * (M0.tF + M0.tR);
rp = roadProfilePSD(ro);
if D > rp.length, warning('maneuverRoughRoad:wrap', 'Run length %g m exceeds the %g m profile: it repeats.', D, rp.length); end
c.transient.roadPSD = rp;
man = struct('name', 'rough road', 'V0', V, 'tEnd', D / V, 'steerFcn', @(t) 0);
res = maneuverSim(c, man, struct('veh', veh, 'useMex', getfield_or(opts, 'useMex', false), 'log_dt', 0.002));
R = roadHoldingMetrics(res, tSettle);
M = res.M;
% analytic quarter car per corner, linearised at the static ride height
qcRatio = zeros(1, 4);
i0 = round(-M.trvGrid0 / M.trvGridD) + 1;
kw = M.kwTab(i0, :);
iv = round(-M.vwGrid0 / M.vwGridD) + 1; dv = 5;                          % +-0.05 m/s secant at the wheel
cs = (M.FdTab(iv + dv, :) - M.FdTab(iv - dv, :)) / (2 * dv * M.vwGridD);
for i = 1:4
    qc = struct('ms', M.Ws(i) / M.g, 'mu', M.mu(i), 'ks', kw(i), 'cs', cs(i), 'kt', M.kt(i), 'ct', M.ct(i), 'Fstat', R.meanFz_N(i));
    Q = quarterCarRoadHolding(qc, rp, V);
    qcRatio(i) = Q.ratio;
end
out.ratio = R.ratio; out.quarterCar = qcRatio;
out.gripFactor = roadGripFactor(M.tp, R.meanFz_N, R.ratio);
out.metrics = R; out.road = rp; out.res = res; out.V_mps = V;
end
