% dev_mr003_stage1k (3 Nov 2026): cross-check of the fixed-bar step-1 surrogate, run in parallel with the suspension solves.
% Front fraction scanned around the stage-1j pick with every point at its OWN best bars (bestArbMMM), mass / CG / wheelbase /
% K held at the pick, scored on FS 2027 (same Tmin, ctx). If the own-bar optimum is at a different front fraction, the
% layout is trimmed with the free components / ballast (no frame change) before the CAD export uses the masses.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1k start %s\n', datestr(now));
L = load(fullfile(out, 'stage1i_surface.mat')); J = load(fullfile(out, 'stage1j.mat'), 'Tmin'); Ly = load(fullfile(out, 'MR003_layout.mat'));
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
P = massProperties(aeroConfig(Ly.car, 'full'));
x0 = [P.frontFraction, P.cgHeight_m, P.total_kg, Ly.car.geometry.wheelbase_m, Ly.car.chassis.torsionalStiffness_NmPerDeg];
fprintf('pick: front %.3f, CG %.0f mm, %.1f kg, L %.3f m, K %.0f\n', x0(1), 1000 * x0(2), x0(3), x0(4), x0(5));
dff = [-0.03 -0.015 0 0.015 0.03]; pts = nan(size(dff)); ff = min(max(x0(1) + dff, L.RS.lo(1)), L.RS.hi(1));
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 5); end, catch, end
Y = nan(numel(dff), 7);
parfor k = 1:numel(dff)
    xk = x0; xk(1) = ff(k); Y(k, :) = mr003SurrogateEvalTimes(xk, base, L.ctx, L.aF, L.aR, L.Vc);   % own best bars
end
for k = 1:numel(dff)
    pts(k) = fsScore2027(Y(k, 1:4), J.Tmin);
    fprintf('  front %.3f -> times %s FS %.2f (bars %s)\n', ff(k), mat2str(Y(k, 1:4), 5), pts(k), mat2str(round(Y(k, 6:7))));
end
[~, kb] = max(pts);
fprintf('OWN-BAR BEST front fraction %.3f vs pick %.3f (gain %.2f pts)\n', ff(kb), x0(1), pts(kb) - pts(3));
save(fullfile(out, 'stage1k.mat'), 'x0', 'ff', 'pts', 'Y');
fprintf('STAGE1K DONE %s\n', datestr(now));
