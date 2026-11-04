% dev_mr005_lfl45 (4 Nov 2026): the LIKE-FOR-LIKE MR005 row of the benchmark on the final geometry - the frame on the SAME
% basis as the earlier cars' (plain CHS joints, FAT 45; metric, <= 6 sizes), scored on the direct sim. The design frame
% (gusseted nodes, FAT 71) is the one in the CAD package. Writes reports/MR005/lfl45.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
A = load(fullfile(out, 'stage3a_A.mat')); F = load(fullfile(out, 'stage3a.mat')); car5 = carMR005(struct('frame', false));
o = struct('score', @mr005Score, 'structure', A.ctxF.structure, 'FS', A.ctxF.FS, 'ppk', A.ctxF.ppk, 'ppK', A.ctxF.ppK, 'maxSkus', 6, 'family', 'metric');
[R, cF, P] = mr005Frame(car5, F.vf, o); m = cF.mass.total_kg; %#ok<NASGU>
fprintf('MR005 final, like-for-like frame (FAT 45): %.2f FS points, %.1f kg car, %.2f kg tubes, stuck %d\n', P, m, R.mass_kg, numel(R.stuck));
save(fullfile(out, 'lfl45.mat'), 'P', 'm', 'R');
fprintf('LFL45 DONE %s\n', datestr(now));
