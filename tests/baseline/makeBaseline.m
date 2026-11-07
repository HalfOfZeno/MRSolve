function B = makeBaseline(part)
%MAKEBASELINE Freeze the pre-refactor regression baseline (refactor step 0, 7 Nov 2026).
%
%   makeBaseline('score')     MR002F FS 2027 points of the CAD-package corners (r77 front + r78 rear), ~17 min
%   makeBaseline('geometry')  corner metrics of those solves + the skeleton CSV regenerated from MR002F_variables.txt
%   makeBaseline('all')       both
%
% Writes tests/baseline/MR002F_<part>.mat. Every refactor step is checked against these files: the scorer must
% reproduce the points, the car spec must reproduce the frame (skeleton CSV), and the corner solves the metrics.
% The score path is deliberately the CURRENT sprint path (dev_mr002f_score: applyFundamentals(mr005fAero(
% carMR002Eref())) -> matchSprings -> mr005fScore) so the number frozen here is the one the refactor must match.
if nargin < 1, part = 'all'; end
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'tests', 'baseline'); rep = fullfile(root, 'reports', 'MR002F');
fF = 'solve_front_car_r77_act75v3.mat'; fR = 'solve_rear_car_r78_act65v3.mat';
[~, git] = system(sprintf('git -C "%s" rev-parse HEAD', root)); git = strtrim(git);
B = struct('git', git, 'when', char(datetime('now')), 'front', fF, 'rear', fR, 'matlab', version);

if any(strcmp(part, {'score', 'all'}))
    warning('off', 'all');
    car0 = applyFundamentals(mr005fAero(carMR002Eref()));
    F = load(fullfile(rep, fF), 'hp'); R = load(fullfile(rep, fR), 'hp');
    c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
    kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
    [car, spr] = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
    t0 = tic; [P, T, A, per] = mr005fScore(car);
    S = B; S.points = P; S.perEvent = per; S.T = T; S.A = A; S.spr = spr; S.wheelRateTarget = kw; S.time_s = toc(t0);
    S.reference = 368.27;  % reports/MR002F/score_solve_rear_car_r78_act65v3.log
    save(fullfile(out, 'MR002F_score.mat'), '-struct', 'S');
    fprintf('BASELINE SCORE %.2f FS pts (reference %.2f, diff %.3g), per event %s, %.0f s\n', P, S.reference, P - S.reference, mat2str(round(per, 2)), S.time_s);
    B.score = S;
end

if any(strcmp(part, {'geometry', 'all'}))
    G = B;
    for ax = {'front', fF; 'rear', fR}.'
        D = load(fullfile(rep, ax{2}));
        G.(ax{1}) = struct('hp', D.hp, 'd1', D.d1, 'g1', D.g1, 'da1', getfield_or(D, 'da1', struct()), 'feasible', D.RR.feasible, 'gMax', D.RR.gMax);
    end
    vf = fullfile(rep, 'CAD', 'MR002F_variables.txt'); csv = fullfile(out, 'MR002F_skeleton_baseline.csv');
    exportSkeletonCSV(vf, csv);
    G.skeletonCsv = fileread(csv); G.variablesTxt = fileread(vf);
    ref = fileread(fullfile(rep, 'CAD', 'MR002F_skeleton_r77_r78.csv'));
    strip = @(s) regexprep(s, '^#[^\n]*\n', '', 'lineanchors');   % header comments carry the timestamp
    G.skeletonMatchesPackage = strcmp(strip(G.skeletonCsv), strip(ref));
    save(fullfile(out, 'MR002F_geometry.mat'), '-struct', 'G');
    fprintf('BASELINE GEOMETRY saved; skeleton regenerated == package r77_r78 csv: %d\n', G.skeletonMatchesPackage);
    B.geometry = G;
end
end
