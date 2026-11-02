% dev_mr002_revD_mass (2 Nov 2026): MR002 rev D mass / CoM study with the CAD positions of the big masses (frame tubes, driver in the Percy v2 posture,
% engine box, diff) replacing their PLACEHOLDER rows, then lap-time sensitivity to front fraction, CG height and mass, then a linearised lever table
% (which component, moved how far, buys how many ms). Geometry = rev D rear variant env MR002_TAG (default b). Read-only; writes tests/results/mr002_revD_mass_<tag>.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
tag = getenv('MR002_TAG'); if isempty(tag), tag = 'b'; end
B = load(fullfile(root, 'reports', 'MR002_revD', ['MR002_revD_rear_' tag '.mat']));
car0 = carMR002(); car0.chassis.rearPostX_mm = 1720; car0.geometry.hpRear = B.hpRear;
car0.geometry.wheelbaseBallJoint_mm = car0.geometry.hpRear.lower.ballJoint0(1) - car0.geometry.hpFront.lower.ballJoint0(1);
car0 = carRederiveTotals(car0);
ev = @(c) evalCar(c);
% --- CAD-informed rows (mass kg, x mm, z mm): see the report for how each was obtained
CAD = {'Chassis frame', 32.8, 841, 384; 'Driver', 75, 813, 444; 'Engine + gearbox', 58, 1385, 270; 'Differential', 8, 1712, 255.8};
carC = car0; C = carC.mass.components;
for k = 1:size(CAD, 1)
    i = find(startsWith({C.name}, CAD{k, 1}), 1); assert(~isempty(i), CAD{k, 1});
    C(i).mass_kg = CAD{k, 2}; C(i).x_mm = CAD{k, 3}; C(i).z_mm = CAD{k, 4}; C(i).tag = 'CAD';
end
carC.mass.components = C; carC.mass.driver_kg = 75; carC = carRederiveTotals(carC);
P0 = massProperties(car0); P1 = massProperties(carC);
fprintf('PLACEHOLDER table : total %.1f kg  CG x %.0f z %.0f mm  front %.1f %%  h_cg %.1f mm\n', P0.total_kg, P0.cg_mm(1), P0.cg_mm(3), 100 * P0.frontFraction, 1000 * P0.cgHeight_m);
fprintf('CAD-informed table: total %.1f kg  CG x %.0f z %.0f mm  front %.1f %%  h_cg %.1f mm\n', P1.total_kg, P1.cg_mm(1), P1.cg_mm(3), 100 * P1.frontFraction, 1000 * P1.cgHeight_m);
disp(P1.table);
t0 = ev(car0); t1 = ev(carC);
fprintf('lap times  [accel skidpad autocross endurance_lap]\n placeholder  %s\n CAD-informed %s\n delta        %s\n', mat2str(t0, 5), mat2str(t1, 5), mat2str(t1 - t0, 3));
% --- scans on the CAD-informed car (scalar edits win over the table: carRederiveTotals switches useComponents off)
ff = 0.36:0.02:0.52; Tf = nan(numel(ff), 4);
for i = 1:numel(ff), c = carC; c.mass.frontFraction = ff(i); Tf(i, :) = ev(c); fprintf('front %.2f -> %s\n', ff(i), mat2str(Tf(i, :), 5)); end
hh = [0.24 0.26 0.28 0.30 0.32 0.34]; Th = nan(numel(hh), 4);
for i = 1:numel(hh), c = carC; c.mass.cgHeight_m = hh(i); Th(i, :) = ev(c); fprintf('h_cg %.3f -> %s\n', hh(i), mat2str(Th(i, :), 5)); end
dm = [-10 -5 0 5 10]; Tm = nan(numel(dm), 4);
for i = 1:numel(dm), c = carC; c.mass.car_kg = P1.car_kg + dm(i); Tm(i, :) = ev(c); fprintf('car mass %+d kg -> %s\n', dm(i), mat2str(Tm(i, :), 5)); end
% --- linearised lever table on the CAD-informed car: Δ(front fraction, h_cg, mass) per move of every row, times the scan slopes
sl = @(T, x, j) polyfit(x(:), T(:, j), 1); wgt = [0 1 1 1];       % weight autocross + skidpad + endurance lap equally (accel is unaffected here)
slope = @(T, x) sum(arrayfun(@(j) wgt(j) * sl(T, x, j) * [1; 0] * 0, 1:4)); %#ok<NASGU>
S = zeros(3, 4); xs = {ff, hh, dm};
for k = 1:3, TT = {Tf, Th, Tm}; for j = 1:4, p = polyfit(xs{k}(:), TT{k}(:, j), 1); S(k, j) = p(1); end, end
Cc = carC.mass.components; m = [Cc.mass_kg]; x = [Cc.x_mm]; z = [Cc.z_mm]; M = sum(m); L = car0.geometry.wheelbase_m * 1000;
rows = {};
for i = 1:numel(Cc)
    if ~Cc(i).sprung && isempty(Cc(i).corner), continue, end
    for mv = {[50 0 0], [-50 0 0], [0 0 25], [0 0 -25]}
        d = mv{1}; dff = -m(i) * d(1) / (M * L); dh = m(i) * d(3) / M / 1000;
        dt = (S(1, :) * dff + S(2, :) * dh) * wgt';
        rows(end + 1, :) = {Cc(i).name, d(1), d(3), 100 * dff, 1000 * dh, dt}; %#ok<AGROW>
    end
end
[~, o] = sort(cell2mat(rows(:, 6))); rows = rows(o, :);
fprintf('\nLEVER TABLE (best first): component | dx mm | dz mm | d(front %%) | d(h_cg) mm | d(autocross+skidpad+endurance lap) s\n');
for i = 1:min(14, size(rows, 1)), fprintf(' %-52s %+4d %+4d  %+6.3f %+6.3f  %+8.4f\n', rows{i, :}); end
save(fullfile(root, 'tests', 'results', ['mr002_revD_mass_' tag '.mat']), 'P0', 'P1', 't0', 't1', 'ff', 'Tf', 'hh', 'Th', 'dm', 'Tm', 'S', 'rows');
fprintf('MASS DONE\n');

function t = evalCar(c)
c = carRederiveTotals(c); c = carDerive(c, 'full');
R = runAllEvents(c, struct(), struct('progress', @(f, m) []));
t = [R.accel.res.lap_time, R.skidpad.res.lap_time, R.autocross.res.lap_time, R.endurance.res.lap_time];
end
