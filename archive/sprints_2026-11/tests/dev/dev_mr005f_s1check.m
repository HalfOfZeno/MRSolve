% dev_mr005f_s1check (5 Nov 2026, MR005-F): is the wide-track stage-1 layout (seed L1650: L 1639, tracks 1400 / 1400,
% +9.4 FS pts on the coarse-bar QSS but 13.1 mm engine-to-tube vs the 15 mm team clearance) really better than design A's
% stations (355.17)? The coarse bar search stalled at the box centre [350 250] on it, and near-identical layouts swung
% 294 <-> 364 pts, so the QSS number alone is not trusted (handoff 5.1 item 2, 6.3: the QSS mis-ranks stability-bound cars).
%  1 repair: grow the engine gap gE (engine moves rearward from the Main Hoop) until the full FS rule layer passes
%  2 score the repaired layout and design A's with the FINE bar search (bestArbMMM defaults) on the QSS
%  3 score both on the 7-DOF (accel / skid / autocross; endurance by the autocross ratio) on those bars
% Writes reports/MR005F/s1check.mat and prints the verdict (switch if the candidate wins by > 3 pts = 2 sigma on BOTH).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR005F');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
fprintf('s1check start %s\n', datestr(now));
C = load(fullfile(out, 'stage1_L1650.mat')); A = load(fullfile(out, 'stage1_ref.mat'));
v = C.RB.v; B = C.B; ok = false;
for dgE = 0:2:40
    v2 = v; v2.gE = v.gE + dgE; S = frameStations(B, v2); R = checkFrameRules(S);
    if R.nFailed == 0, ok = true; break, end
end
fprintf('repair: gE %.1f -> %.1f mm, rules failing %d\n', v.gE, v2.gE, R.nFailed);
cB = C.cB; tr = [C.cB.geometry.trackFront_m C.cB.geometry.trackRear_m]; dg = v2.gE - v.gE;
%% the engine gap moves the engine, half the fuel and the exhaust rearward (frameLayoutApply's rules); frame mass / K kept
Cm = cB.mass.components; mv = {'Engine + gearbox', 1; 'Fuel + tank', 0.5; 'Exhaust', 1};
for q = 1:size(mv, 1), i = find(strncmpi({Cm.name}, mv{q, 1}, numel(mv{q, 1})), 1); if ~isempty(i), Cm(i).x_mm = Cm(i).x_mm + mv{q, 2} * dg; end, end
cB.mass.components = Cm; cB = carRederiveTotals(cB);
cars = {A.cB, cB}; nm = {'design A stations', sprintf('wide track L %.0f, tracks %.0f/%.0f', S.L, 1000 * tr)};
Pq = nan(1, 2); Pt = nan(1, 2); Tq = nan(2, 4); Tt = nan(2, 4); bars = nan(2, 2);
for k = 1:2
    c = cars{k}; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
    if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
    if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    cf = aeroConfig(c, 'full'); if isfield(cf, 'derived'), cf = rmfield(cf, 'derived'); end
    if isfield(cf.sim, 'ayScale'), cf.sim = rmfield(cf.sim, 'ayScale'); end
    t0 = tic; cf = bestArbMMM(cf); bars(k, :) = [cf.setup.arbFront_NmPerDeg cf.setup.arbRear_NmPerDeg];
    cq = cf; cq.sim.ayScale = ayCalibration(cq, Vc, @mmdOneSided); [~, info] = eventPoints('points', cq, ctx); Tq(k, :) = info.times; Pq(k) = fsScore2027(Tq(k, :), Tmin);
    fprintf('%-38s fine bars %s: QSS %.2f pts %s (%.0f s)\n', nm{k}, mat2str(round(bars(k, :))), Pq(k), mat2str(Tq(k, :), 5), toc(t0));
    Tt(k, :) = Tq(k, :); ev = {'Acceleration', 'Skidpad', 'Autocross'};
    for e = 1:3
        try, o = runEvent(cf, ev{e}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(k, e) = o.res.lap_time; catch err, fprintf('  %s transient failed: %s\n', ev{e}, err.message); end
    end
    Tt(k, 4) = Tq(k, 4) * Tt(k, 3) / Tq(k, 3); Pt(k) = fsScore2027(Tt(k, :), Tmin);
    fprintf('%-38s 7-DOF %.2f pts %s\n', nm{k}, Pt(k), mat2str(Tt(k, :), 5));
end
switchIt = ok && Pq(2) > Pq(1) + 3 && Pt(2) > Pt(1) + 3;
fprintf('VERDICT: candidate %+.2f QSS, %+.2f 7-DOF vs design A stations -> %s\n', Pq(2) - Pq(1), Pt(2) - Pt(1), ternary(switchIt, 'SWITCH to the wide-track layout', 'KEEP design A stations'));
save(fullfile(out, 's1check.mat'), 'Pq', 'Pt', 'Tq', 'Tt', 'bars', 'nm', 'switchIt', 'v2', 'S', 'cB', 'ok');
fprintf('S1CHECK DONE %s\n', datestr(now));
function y = ternary(c, a, b), if c, y = a; else, y = b; end, end
