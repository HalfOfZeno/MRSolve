% b009: (rehash: b007's floor trade ran on a cached aeroFloorDefaults without the inlet kick) floor scorings again
rehash; clear functions; %#ok<CLFUNC>
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
fl = aeroFloorDefaults(); fprintf('kick field present: %d (%.3f m over %.2f m)\n', isfield(fl, 'inletKick_m'), fl.inletKick_m, fl.inletL_m);
r9 = L0.endurance{9}; tr = struct('t', r9.t, 'V', r9.V);
C25 = struct('n', 2, 'W', 0.33, 'H', 0.35, 'Fd', 0.032, 'rin', 0.6, 'rex', 0.45);
F_A = struct('x_le', -0.2615, 'x_d', 1.40, 'th1_deg', 4, 'th2_deg', 20, 'b_m', 0.4755, 'nTunnels', 1, 'outerExtra_m', 0.15);
F_B = rmfield(F_A, 'outerExtra_m');
F_C = struct();
F_D = struct('x_le', 0.10, 'x_d', 1.29, 'th1_deg', 6, 'th2_deg', 20, 'b_m', 0.4755, 'outerExtra_m', 0.15);
F_E = struct('x_le', -0.2615, 'x_d', 1.40, 'th1_deg', 4, 'th2_deg', 16, 'b_m', 0.4755);
L = {'S2A floor A (x_d 1.40, 4/20, outer 0.15)', struct('trace', tr, 'cool', C25, 'floor', F_A);
     'S2B floor A without outer', struct('trace', tr, 'cool', C25, 'floor', F_B);
     'S2C floor r2-like (1.29, 8/18)', struct('trace', tr, 'cool', C25, 'floor', F_C);
     'S2D floor x_le 0.10, 1.29 6/20, outer', struct('trace', tr, 'cool', C25, 'floor', F_D);
     'S2E floor 1.40 4/16', struct('trace', tr, 'cool', C25, 'floor', F_E)};
fid = fopen(fullfile(BD, 'work', 'b009_progress.txt'), 'w'); R9 = struct('name', L(:, 1), 'S', [], 'rec', []);
for q = 1:size(L, 1)
    t0 = tic; [c, rec] = bodyBuildCar(car0, info0, L{q, 2}); tb = toc(t0); S = fsScoreCar(c, ctx, 'qss'); R9(q).S = S; R9(q).rec = rec;
    s = sprintf('%-44s cap %.3f unc %.4f FSG %.4f | dU %+.3f | static ClA %.3f CdA %.3f CoP %.4f | floor %.3f / %.4f @ %.3f kSpan %.3f rules %d | mass %.2f | times %s bars %s (build %.0f s, %.0f s)', L{q, 1}, ...
        S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, S.pointsUncapped.total - S0.pointsUncapped.total, rec.static, ...
        rec.floorClA, rec.floorCdA, rec.floorXcp, rec.shape.kSpan, rec.rules.pass, rec.mass, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), tb, toc(t0));
    fprintf('%s\n', s); fprintf(fid, '%s\n', s);
end
fclose(fid); save(fullfile(BD, 'work', 'b009_scores.mat'), 'R9', 'L');
