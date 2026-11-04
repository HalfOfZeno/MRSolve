% dev_mr005_frame (4 Nov 2026): MR005 STEP 3b - the tube-size sweep (user, 4 Nov: "minimize number of tube sizes"): the
% frame members of the picked MR005 geometry with at most k distinct tube sizes, k = 2..6 imperial and 3 / 4 / 6 metric,
% one parfor worker per (family, k). Same method and context as the pick (stage3a.mat: kerb factors, fatigue spectrum,
% exchange rates). Each frame is priced by the optimiser's own points (R.pointsDelta vs the MR003-size baseline on this
% topology, at this car's exchange rates); stage 3c scores the chosen one on the direct lap sim.
% Writes reports/MR005/frame_<family>_sku<k>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 SKU sweep start %s\n', datestr(now));
A = load(fullfile(out, 'stage3a.mat')); car5 = carMR005(struct('frame', false));
cfg = {'imperial', 2; 'imperial', 3; 'imperial', 4; 'imperial', 5; 'imperial', 6; 'metric', 3; 'metric', 4; 'metric', 6};
lst = getenv('MR005_SKULIST'); if ~isempty(lst), c2 = cellfun(@(c) strsplit(c, ':'), strsplit(lst, ','), 'UniformOutput', false); cfg = vertcat(c2{:}); cfg(:, 2) = num2cell(str2double(cfg(:, 2))); end
try, if isempty(gcp('nocreate')), parpool('Processes', min(size(cfg, 1), 6)); end, catch ME, fprintf('no pool: %s\n', ME.message); end
ctxF = A.ctxF; vf = A.vf; n = size(cfg, 1);
parfor q = 1:n
    warning('off', 'all');
    fam = cfg{q, 1}; k = cfg{q, 2};
    o = struct('score', @mr005Score, 'structure', ctxF.structure, 'FS', ctxF.FS, 'ppk', ctxF.ppk, 'ppK', ctxF.ppK, 'maxSkus', k, 'family', fam, 'noScore', true);
    try
        [R, ~, P, info] = mr005Frame(car5, vf, o); info = rmfield(info, 'FM');
        mr005ParSave(fullfile(out, sprintf('frame_%s_sku%d.mat', fam, k)), R, P, k, fam, info);
        fprintf('FRAME %s <= %d: %.2f kg, %d SKUs, pointsDelta %+.2f, stuck %d\n', fam, k, R.mass_kg, height(R.skus), R.pointsDelta, numel(R.stuck));
    catch err
        fprintf('FRAME %s <= %d failed: %s\n', fam, k, err.message);
    end
end
fprintf('SKU SWEEP DONE %s\n', datestr(now));

