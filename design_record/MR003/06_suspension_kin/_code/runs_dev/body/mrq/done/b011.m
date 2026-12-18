% b011: floor scorings after the aeroFloor moment fix (zone CoP 0/0 at low-suction ride heights)
rehash;
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
C25 = struct('n', 2, 'W', 0.33, 'H', 0.35, 'Fd', 0.032, 'rin', 0.6, 'rex', 0.45);
FL = {'S2A x_d 1.40, 4/20, outer 0.15', struct('x_d', 1.40, 'th1_deg', 4, 'th2_deg', 20, 'outerExtra_m', 0.15);
      'S2C r2-like (1.29, 8/18)', struct();
      'S2D x_le 0.10, 1.29 6/20, outer 0.15', struct('x_le', 0.10, 'th1_deg', 6, 'th2_deg', 20, 'outerExtra_m', 0.15);
      'S2E x_d 1.40 4/16', struct('x_d', 1.40, 'th1_deg', 4, 'th2_deg', 16);
      'S2F x_d 1.10 8/16', struct('x_d', 1.10, 'th1_deg', 8, 'th2_deg', 16);
      'S2G 1.29 8/12', struct('th2_deg', 12);
      'S2H r2-like, b 0.40', struct('b_m', 0.40);
      'S2I r2-like, x_le 0.30', struct('x_le', 0.30)};
fid = fopen(fullfile(BD, 'work', 'b011_progress.txt'), 'w'); R11 = struct('name', FL(:, 1), 'S', [], 'rec', []);
for q = 1:size(FL, 1)
    t0 = tic; [c, rec] = bodyBuildCar(car0, info0, struct('trace', tr, 'cool', C25, 'floor', FL{q, 2})); S = fsScoreCar(c, ctx, 'qss'); R11(q).S = S; R11(q).rec = rec;
    m = c.aero.maps.full; cpr = [min(m.CoP(:)) max(m.CoP(:))];
    s = sprintf('%-36s cap %.3f unc %.4f FSG %.4f | dU %+.3f | static ClA %.3f CdA %.3f CoP %.4f (map CoP %.2f..%.2f) | floor %.3f / %.4f @ %.3f | mass %.2f | times %s bars %s (%.0f s)', FL{q, 1}, ...
        S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, S.pointsUncapped.total - S0.pointsUncapped.total, rec.static, cpr, ...
        rec.floorClA, rec.floorCdA, rec.floorXcp, rec.mass, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), toc(t0));
    fprintf('%s\n', s); fprintf(fid, '%s\n', s);
end
fclose(fid); save(fullfile(BD, 'work', 'b011_scores.mat'), 'R11', 'FL');
