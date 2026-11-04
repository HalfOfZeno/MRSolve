% dev_mr005f_aero2 (5 Nov 2026, MR005-F): the aero target re-verified on the best-of-two-bar-searches scorer (mr005fScore).
% The first scan (dev_mr005f_aero) used mr005Score's coarse bars only; s1check then showed the bars alone can move the
% score by ~50 pts at this aero level, so the target is re-checked at ClA 4.55 (MR005 / MR004 level), 5.0 and 5.45 (the
% FS T 8.2 box cap) with the bars chosen by points. The target written to aero_target.mat is the best of these.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F');
fprintf('aero re-check start %s\n', datestr(now));
AT = load(fullfile(out, 'aero_target.mat')); ClA = [4.55 5.0 AT.cap]; P = nan(size(ClA)); used = cell(size(ClA)); Tq = nan(numel(ClA), 4);
for i = 1:numel(ClA)
    c = mr005fAero(carMR005(), ClA(i)); t0 = tic;
    [P(i), Tq(i, :), ~, ~, info] = mr005fScore(c); used{i} = info.used;
    fprintf('ClA %.2f: %.2f FS pts (coarse %.2f / fine %.2f, used %s) %s (%.0f s)\n', ClA(i), P(i), info.coarse.P, info.fine.P, info.used, mat2str(Tq(i, :), 5), toc(t0));
end
[Pb, ib] = max(P); target = ClA(ib); S = AT.S; LD = AT.LD; CdAb = AT.CdAb; cap = AT.cap; recheck = table(ClA(:), P(:), used(:), Tq, 'VariableNames', {'ClA_m2', 'fsPointsBestBars', 'bars', 'times_s'});
save(fullfile(out, 'aero_target.mat'), 'S', 'target', 'LD', 'CdAb', 'cap', 'recheck'); writetable(recheck, fullfile(out, 'MR005F_aero_recheck.csv'));
fprintf('AERO TARGET (best bars): ClA %.2f m^2 -> %.2f pts\nAERO2 DONE %s\n', target, Pb, datestr(now));
