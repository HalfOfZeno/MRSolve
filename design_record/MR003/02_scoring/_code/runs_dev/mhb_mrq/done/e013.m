% e013 (task 1, final pack): mhbTabs63b.m with (i) the r6.2 orientation counted as passing only if its static rod-end tilt is within the 14 deg of the MM-5 spacer stack,
% (ii) the doubler credited as a fully welded saddle (t0,eff = t0 + td, no bare-tube check; the conservative model of e010 is reported as the bound), doublers 1.0 / 1.5 / 2.0 / 3.0 mm.
S13 = struct(); S13.src = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabs63b.m');
S13.rep = {'TDL = [1.0 1.2 1.5 2.0 2.5 3.0];', 'TDL = [1.0 1.5 2.0 3.0];'; 'g.t0 = sqrt(FR.t(ej) ^ 2 + tdj ^ 2);', 'g.t0 = FR.t(ej) + tdj;'; 'if tdj > 0, gB = g;', 'if false, gB = g;';
    '''pass'', all(v <= 1) && U.host <= 1,', '''pass'', all(v <= 1) && U.host <= 1 && (oo == 1 || tilt <= MISLIM),';
    'both orientations fail the wall (r6.3 %.2f, r6.2 %.2f)', 'r6.3 wall %.2f; r6.2 wall %.2f but static rod-end tilt %.1f deg > 14 (MM-5 spacer stack)'; 'a.U.host, b.U.host, c.td', 'a.U.host, b.U.host, b.tilt, c.td';
    '% mhbTabs63b.m (shadow script, run by queue job e009) - task 1', '% mhbTabs63b_final.m (shadow script, run by queue job e013; doubler as a welded saddle, r6.2 needs tilt <= 14) - task 1'};
for j = 1:size(S13.rep, 1), fprintf('rep %d hits %d\n', j, numel(strfind(S13.src, S13.rep{j, 1}))); S13.src = strrep(S13.src, S13.rep{j, 1}, S13.rep{j, 2}); end
S13.f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabs63b_final.m'; fid = fopen(S13.f, 'w'); fwrite(fid, S13.src); fclose(fid);
try, evalc('run(S13.f)'); load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b\tab_design_r6p3b.mat', 'S8');
    for k = 1:8, c = S8.CH(k); fprintf('CHOICE %s: %s, doubler %.1f on %s (%.3f kg/side), wall %.2f, plates t %d, utils %s, rod-end tilt %.1f | %s\n', c.pickup, char(string(c.orient)), c.td, strjoin(c.dbl, '+'), c.mDbl, c.U.host, c.t, num2str(c.v, '%.2f '), c.tilt, c.why); end
    fprintf('doubler mass total both sides %.3f kg; plate mass of the 16 wishbone tabs (both sides) %.3f kg\n', 2 * sum([S8.CH.mDbl]), 2 * sum([S8.CH.mPlates]));
catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
