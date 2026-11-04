% dev_mr005_designbasis (4 Nov 2026): what the frame's DESIGN BASIS costs (user, 4 Nov: "what about reducing the fatigue
% class and the load we're designing for?"). Each case re-sizes the MR005 frame (metric, <= 6 sizes) from the gusseted-node
% basis (FAT 71) and relaxes ONE input, then all of them together:
%   life 550 km   half the one-season budget (allowable stress range x 2^(1/5) = +15 %, m 5)
%   kerb 15 mm    the rare vertical case from a 15 mm kerb at the cornering V95 instead of 25 mm (36-state transient)
%   gammaMf 1.0   EN 1993-1-9 Table 3.1's LOW-consequence factor (the frame is primary structure: 1.15 is the right one -
%                 shown for the record only)
% Writes reports/MR005/MR005_design_basis.csv.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 design-basis sensitivity start %s\n', datestr(now));
A = load(fullfile(out, 'stage3a.mat')); car5 = carMR005(struct('frame', false));
K15 = kerbStrikeLoads(car5, struct('height_m', 0.015)); st15 = A.ctxF.structure; st15.loadFactors.bumpG = K15.factor; st15.loadFactors.curbVerticalG = K15.factor;
fprintf('15 mm kerb: vertical factor F %.2f / R %.2f (25 mm: %s)\n', K15.factor, mat2str(A.ctxF.structure.loadFactors.bumpG, 3));
cases = {'FAT 71 (gusseted nodes) - reference', 71, 1, false, 1.15; 'FAT 71 + life 550 km', 71, 0.5, false, 1.15; 'FAT 71 + kerb 15 mm', 71, 1, true, 1.15; ...
         'FAT 71 + gammaMf 1.0 (not justified)', 71, 1, false, 1.0; 'FAT 71 + life 550 km + kerb 15 mm', 71, 0.5, true, 1.15};
rows = cell(0, 6);
for q = 1:size(cases, 1)
    FS = A.ctxF.FS; FS.FAT = cases{q, 2}; FS.nLapsLife = FS.nLapsLife * cases{q, 3}; FS.designLife_km = FS.designLife_km * cases{q, 3}; FS.gammaMf = cases{q, 5};
    st = A.ctxF.structure; if cases{q, 4}, st = st15; end
    o = struct('score', @mr005Score, 'structure', st, 'FS', FS, 'ppk', A.ctxF.ppk, 'ppK', A.ctxF.ppK, 'maxSkus', 6, 'family', 'metric', 'noScore', true);
    try
        R = mr005Frame(car5, A.vf, o);
        rows(end + 1, :) = {cases{q, 1}, R.mass_kg, height(R.skus), numel(R.stuck), R.pointsDelta, strjoin(R.stuck', ', ')}; %#ok<SAGROW>
    catch err
        fprintf('%s failed: %s\n', cases{q, 1}, err.message);
    end
end
T = cell2table(rows, 'VariableNames', {'basis', 'tube_kg', 'nSkus', 'stuck', 'pointsVsBaseline', 'stuckMembers'}); disp(T);
writetable(T, fullfile(out, 'MR005_design_basis.csv'));
fprintf('DESIGNBASIS DONE %s\n', datestr(now));
