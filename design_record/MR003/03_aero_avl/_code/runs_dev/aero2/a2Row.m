function s = a2Row(lab, c, ctx)
%A2ROW Shadow helper (aero rev B study, 19 Nov 2026): one fsScoreCar run printed as one line (main + stretch benchmark).
t0 = tic;
try
    S = fsScoreCar(c, ctx, 'qss');
    st = [NaN NaN]; se = [NaN NaN NaN NaN];
    try, st = [S.stretch.pointsCapped.total S.stretch.pointsUncapped.total]; se = S.stretch.pointsUncapped.perEvent(:)'; catch, end
    s = sprintf('%-34s main cap %.2f unc %.3f %s | stretch cap %.3f unc %.3f %s | t %s | bars %s | %.0f s', lab, S.pointsCapped.total, ...
        S.pointsUncapped.total, mat2str(round(S.pointsUncapped.perEvent(:)', 2)), st(1), st(2), mat2str(round(se, 2)), mat2str(round(S.times(:)', 3)), mat2str(round(S.bars(:)')), toc(t0));
catch e
    s = sprintf('%-34s ERROR %s', lab, e.message);
end
fprintf('%s\n', s);
end
