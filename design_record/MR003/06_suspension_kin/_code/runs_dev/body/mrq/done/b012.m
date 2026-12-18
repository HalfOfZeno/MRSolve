% b012: around floor A; nTunnels; outer width; and a rear-wing load scale (balance guidance for the aero chat)
rehash;
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
C25 = struct('n', 2, 'W', 0.33, 'H', 0.35, 'Fd', 0.032, 'rin', 0.6, 'rex', 0.45);
FA = struct('x_d', 1.40, 'th1_deg', 4, 'th2_deg', 20, 'outerExtra_m', 0.15);
FL = {'A2 floor A, 2 tunnels per side', setfield(FA, 'nTunnels', 2), 1;
      'A3 floor A, outer 0.26 (|Y| 735.5)', setfield(FA, 'outerExtra_m', 0.26), 1;
      'A4 floor A, x_d 1.50', setfield(FA, 'x_d', 1.50), 1;
      'A5 floor A, th2 18', setfield(FA, 'th2_deg', 18), 1;
      'A6 floor A, x_d 1.40 th1 2', setfield(FA, 'th1_deg', 2), 1;
      'W85 floor A + rear wing load x0.85', FA, 0.85;
      'W70 floor A + rear wing load x0.70', FA, 0.70;
      'W55 floor A + rear wing load x0.55', FA, 0.55};
fid = fopen(fullfile(BD, 'work', 'b012_progress.txt'), 'w'); R12 = struct('name', FL(:, 1), 'S', [], 'rec', []);
for q = 1:size(FL, 1)
    t0 = tic; i2 = info0; k = FL{q, 3}; i2.P.rw.ClA = info0.P.rw.ClA * k; i2.P.rw.CdA = info0.P.rw.CdA * k;
    c0_ = car0; if k ~= 1, mc = c0_.mass.components; j = find(strcmp({mc.name}, 'Rear wing')); mc(j).mass_kg = 4.10 * (0.3 + 0.7 * k); c0_.mass.components = mc; end
    [c, rec] = bodyBuildCar(c0_, i2, struct('trace', tr, 'cool', C25, 'floor', FL{q, 2})); S = fsScoreCar(c, ctx, 'qss'); R12(q).S = S; R12(q).rec = rec;
    m = c.aero.maps.full; cpr = [min(m.CoP(:)) max(m.CoP(:))];
    s = sprintf('%-38s cap %.3f unc %.4f FSG %.4f | dU %+.3f | static ClA %.3f CdA %.3f CoP %.4f (map %.2f..%.2f) | floor %.3f / %.4f @ %.3f rules %d | mass %.2f | times %s bars %s (%.0f s)', FL{q, 1}, ...
        S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, S.pointsUncapped.total - S0.pointsUncapped.total, rec.static, cpr, ...
        rec.floorClA, rec.floorCdA, rec.floorXcp, rec.rules.pass, rec.mass, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), toc(t0));
    fprintf('%s\n', s); fprintf(fid, '%s\n', s);
end
fclose(fid); save(fullfile(BD, 'work', 'b012_scores.mat'), 'R12', 'FL');
