% dev_mr005_fatsens (4 Nov 2026): how much frame mass the NODE DETAIL buys. MR005's stuck members fail the 1100 km fatigue
% check at the welded joints (EN 1993-1-9 Table 8.7: unreinforced CHS joint, FAT 45 at equal walls, up to 90 at a chord /
% brace wall ratio >= 2). A gusseted or chord-reinforced node is a better detail: the same frame re-sized with the joint
% class at 71 (IIW FAT 71, a fillet-welded attachment with the load carried through a gusset) and 90 (= the Table 8.7
% ceiling: every node detailed as thick-chord), the rest of the method unchanged. Writes reports/MR005/fatsens.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
A = load(fullfile(out, 'stage3a.mat')); car5 = carMR005(struct('frame', false)); rows = cell(0, 6);
for fat = [71 90]
    FS = A.ctxF.FS; FS.FAT = fat; FS.detail = sprintf('reinforced node, FAT %d', fat);
    o = struct('score', @mr005Score, 'structure', A.ctxF.structure, 'FS', FS, 'ppk', A.ctxF.ppk, 'ppK', A.ctxF.ppK, 'maxSkus', 6, 'family', 'imperial', 'noScore', true);
    [R, ~, ~, info] = mr005Frame(car5, A.vf, o);
    rows(end + 1, :) = {fat, R.mass_kg, R.Kcar_NmPerDeg, numel(R.stuck), R.pointsDelta, strjoin(R.stuck', ', ')}; %#ok<SAGROW>
    fprintf('FAT %d: %.2f kg tubes, K %.0f, stuck %d, %+.2f pts vs baseline\n', fat, R.mass_kg, R.Kcar_NmPerDeg, numel(R.stuck), R.pointsDelta);
end
T = cell2table(rows, 'VariableNames', {'FAT_MPa', 'tube_kg', 'K_NmPerDeg', 'stuck', 'pointsVsBaseline', 'stuckMembers'}); disp(T);
save(fullfile(out, 'fatsens.mat'), 'T'); writetable(T, fullfile(out, 'MR005_fatigue_detail_sensitivity.csv'));
fprintf('FATSENS DONE %s\n', datestr(now));
