% e011 (task 1): the three pickups no orientation / doubler fixes (FLFAI, FUFAI, RLRAI): a local size step of the host tube instead (both orientations), and the doubler with an
% optimistic model (t0,eff = t0 + td, no bare-tube check) as a bracket. Builds mhbTabsVar.m from mhbTabs63b.m (loop only, no file output).
S11 = struct(); S11.src = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabs63b.m'); k = strfind(S11.src, '% ---- choice per pickup'); S11.src = S11.src(1:k - 1);
S11.rep = {'Me.members.tube(r) = {''C''};', 'Me.members.tube(r) = {''C''}; for kk = 1:size(TABVAR, 1), Me.members.tube(isPair(Me, TABVAR{kk, 1}, TABVAR{kk, 2})) = TABVAR(kk, 3); end';
    'C8 = {''FLFAI'', ''FLRAI'', ''FUFAI'', ''FURAI'', ''RLFAI'', ''RLRAI'', ''RUFAI'', ''RURAI''};', 'C8 = TABPK;'; 'TDL = [1.0 1.2 1.5 2.0 2.5 3.0];', 'TDL = TABTD;';
    'g.t0 = sqrt(FR.t(ej) ^ 2 + tdj ^ 2);', 'g.t0 = sqrt(FR.t(ej) ^ 2 + tdj ^ 2); if TABOPT, g.t0 = FR.t(ej) + tdj; end'; 'if tdj > 0, gB = g;', 'if tdj > 0 && ~TABOPT, gB = g;'; 'for k = 1:8', 'for k = 1:numel(C8)'};
for j = 1:size(S11.rep, 1), fprintf('rep %d hits %d\n', j, numel(strfind(S11.src, S11.rep{j, 1}))); S11.src = strrep(S11.src, S11.rep{j, 1}, S11.rep{j, 2}); end
S11.f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabsVar.m'; fid = fopen(S11.f, 'w'); fwrite(fid, S11.src); fclose(fid);
S11.var = {'optimistic doubler, r6.3b sizes', {}, {'FLFAI', 'FLRAI', 'FUFAI', 'RLRAI'}, true, [1.0 1.5 2.0 3.0];
    'PL-PU C', {'PL', 'PU', 'C'}, {'FUFAI'}, false, 1.0; 'PL-PU B', {'PL', 'PU', 'B'}, {'FUFAI'}, false, 1.0;
    'PL node tubes B', {'PL', 'F1', 'B'; 'BT', 'PL', 'B'; 'BB', 'PL', 'B'; 'PL', 'F8', 'B'}, {'FLFAI'}, false, 1.0; 'PL node tubes A', {'PL', 'F1', 'A'; 'BT', 'PL', 'A'; 'BB', 'PL', 'A'; 'PL', 'F8', 'A'}, {'FLFAI'}, false, [1.0 2.0];
    'CL-PB B', {'CL', 'PB', 'B'}, {'RLRAI', 'RLFAI'}, false, 1.0; 'CL-PB A', {'CL', 'PB', 'A'}, {'RLRAI', 'RLFAI'}, false, 1.0; 'PB-PM A', {'PB', 'PM', 'A'}, {'RLRAI', 'RURAI'}, false, 1.0};
S11.out = cell(size(S11.var, 1), 1);
for iv = 1:size(S11.var, 1)
    TABVAR = S11.var{iv, 2}; TABPK = S11.var{iv, 3}; TABOPT = S11.var{iv, 4}; TABTD = S11.var{iv, 5}; fprintf('\n######## VARIANT %s\n', S11.var{iv, 1});
    try, run(S11.f); S11.out{iv} = RS;
        L0 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\frame\r6p2_export_inputs.mat', 'Me'); M0 = L0.Me; M0.members.tube(isPair(M0, 'PU', 'RK') | isPair(M0, 'RK', 'RK_')) = {'C'}; M1 = M0;
        for kk = 1:size(TABVAR, 1), M1.members.tube(isPair(M1, TABVAR{kk, 1}, TABVAR{kk, 2})) = TABVAR(kk, 3); end
        F0 = bfeBuild(M0); F1 = bfeBuild(M1); fprintf('tube mass change of the variant (both sides): %+.3f kg\n', sum(7.85e-6 * F1.A .* F1.L) - sum(7.85e-6 * F0.A .* F0.L));
    catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
end
save('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3b\tab_variants_r6p3b.mat', 'S11');
