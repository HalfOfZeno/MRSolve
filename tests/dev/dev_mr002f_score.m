% dev_mr002f_score (5 Nov 2026): FS 2027 points (mr005fScore, 10-20 min) of one front + rear corner pair, cached for
% dev_mr002f_build so a front is scored as soon as its chain saves instead of after the last one.
% env MR002F_FRONT, MR002F_REAR = solve file names in reports/MR002F. Writes reports/MR002F/score_<front>__<rear>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F');
fF = getenv('MR002F_FRONT'); fR = getenv('MR002F_REAR');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
F = load(fullfile(out, fF), 'hp'); R = load(fullfile(out, fR), 'hp');
t0 = tic; [P, T, A, per] = mr005fScore(mr005fSetFront(car0, F.hp, R.hp));
[~, nf] = fileparts(fF); [~, nr] = fileparts(fR);
save(fullfile(out, sprintf('score_%s__%s.mat', nf, nr)), 'P', 'T', 'A', 'per', 'fF', 'fR');
fprintf('SCORE %s + %s: %.2f FS pts (%.0f s); per event %s\n', fF, fR, P, toc(t0), mat2str(round(per, 2)));
