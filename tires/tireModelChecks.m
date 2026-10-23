function chk = tireModelChecks(tp, verbose)
%TIREMODELCHECKS Physics sanity checks on a tyre parameter set - the same
% checks tests/tires/test_tire_model.m locks, callable on a fitted set.
%   chk = tireModelChecks(tp)      chk.ok and one logical per check
if nargin < 2, verbose = false; end
chk = struct();
Fz = linspace(tp.valid.Fz(1), tp.valid.Fz(2), 40)';
al = linspace(-tp.valid.alpha_deg, tp.valid.alpha_deg, 121);
[~, Fy] = tireForces(repmat(al, numel(Fz), 1), 0, repmat(Fz, 1, numel(al)), 0, tp);
Fyp = max(Fy, [], 2);
chk.finite = all(isfinite(Fy(:)));
chk.peakForceMonotoneInLoad = all(diff(Fyp) > 0);                    % more load -> more peak force
[muy, mux] = tire_mu(Fz, tp);
chk.muDecreasesWithLoad = all(diff(muy) <= 0) && all(diff(mux) <= 0);
chk.oddSymmetry = max(abs(Fy + fliplr(Fy)), [], 'all') < 0.02 * max(abs(Fy(:)));    % Fy(-a) ~ -Fy(a) at zero camber (small ply-steer offsets allowed)
[~, imax] = max(Fy, [], 2); apk = abs(al(imax));
chk.peakSlipAngleSane = all(apk >= 3 & apk <= 14);                    % typical racing slick 5-10 deg at design loads, later at very high load
[~, ~, ~, d] = tireForces(0, 0, tp.Fz0, 0, tp);
CyDeg = d.Cy * pi/180;
chk.corneringStiffnessSane = CyDeg > 0.08 * tp.Fz0 && CyDeg < 0.6 * tp.Fz0;   % N/deg per N of load, wide band
FyPeak0 = tire_peak_forces(tp.Fz0, tp, 0);
FyPeak3 = tire_peak_forces(tp.Fz0, tp, 3);
FyPeakM3 = tire_peak_forces(tp.Fz0, tp, -3);
chk.camberHelpsTowardTurn = FyPeak3 > FyPeak0 && FyPeakM3 < FyPeak0;
[~, Fyc] = tireForces(8, 0.15, tp.Fz0, 0, tp); [~, Fyp0] = tireForces(8, 0, tp.Fz0, 0, tp);
chk.combinedSlipReducesFy = Fyc < Fyp0;
[Fx0, ~] = tireForces(0, 0.15, tp.Fz0, 0, tp); [Fxc, ~] = tireForces(8, 0.15, tp.Fz0, 0, tp);
chk.combinedSlipReducesFx = Fxc < Fx0;
chk.zeroAtZeroLoad = all(abs(tireForces(5, 0.05, 0, 0, tp)) < 1e-9);
chk.ok = all(cellfun(@(f) all(chk.(f)), setdiff(fieldnames(chk), {'ok'})));
if verbose
    fn = fieldnames(chk);
    for k = 1:numel(fn), fprintf('  %-32s %d\n', fn{k}, all(chk.(fn{k}))); end
end
end
