% dev_mr002f_score (5 Nov 2026): FS 2027 points (mr005fScore, 10-20 min) of one front + rear corner pair, cached for
% dev_mr002f_build so a front is scored as soon as its chain saves instead of after the last one.
% env MR002F_FRONT, MR002F_REAR = solve file names in reports/MR002F. Writes reports/MR002F/score_<front>__<rear>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F');
fF = getenv('MR002F_FRONT'); fR = getenv('MR002F_REAR');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
F = load(fullfile(out, fF), 'hp'); R = load(fullfile(out, fR), 'hp');
% springs matched to MR002E's wheel rates at the corner's own motion ratios (car/matchSprings: a re-solved corner kept
% MR002E's springs and was scored at half the front wheel rate - r21 + r11 333.79, invalid)
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
[car, spr] = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
fprintf('springs %s lb/in -> wheel rates %s N/mm (MR002E %s), MR %s\n', mat2str(round(spr.springLbIn)), mat2str(round(spr.wheelRate_Npmm, 1)), mat2str(round(kw, 1)), mat2str(round(spr.motionRatio, 3)));
t0 = tic; [P, T, A, per] = mr005fScore(car);
[~, nf] = fileparts(fF); [~, nr] = fileparts(fR);
save(fullfile(out, sprintf('score_%s__%s.mat', nf, nr)), 'P', 'T', 'A', 'per', 'fF', 'fR', 'spr');
fprintf('SCORE %s + %s: %.2f FS pts (%.0f s); per event %s\n', fF, fR, P, toc(t0), mat2str(round(per, 2)));
