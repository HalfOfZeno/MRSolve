function G = msGreedy(M, EV, tag, logf)
%MSGREEDY Mass study: greedy backward elimination over the removable non-rule members. EV(M) -> msEval result (r.ok, r.pts2 ...).
% Each step applies the feasible action with the highest points (pair-gusset convention pts2); stops when no action is feasible.
% Kept by rule or by task: rule classes, plates, engine, LNK, RK-RK_, M8-EB / M8_-EA, BT-BX / BX-PU_ (front damper node),
% PL-PU, PU-RK, RK-F8, rear cage CU-PM CL-PB PB-PM PM-PT, bulkhead diagonal BB-BT_ (T 3.17.7).
X = {'floorXbb', {'BB','BF'; 'BF','F1_'}; 'floorX', {'PL','PX'; 'PX','F1_'}; 'FHplaneX', {'F7','HX'; 'HX','F1_'}; 'PTCU', {'PT','CU'}; 'PLF7', {'PL','F7'}};
act = struct('name', {}, 'grp', {}, 'pairs', {}, 'mode', {});
for k = 1:size(X, 1)
    act(end + 1) = struct('name', ['-' X{k, 1}], 'grp', X{k, 1}, 'pairs', {X{k, 2}}, 'mode', 'all'); %#ok<AGROW>
    act(end + 1) = struct('name', ['half ' X{k, 1} ' (keep L)'], 'grp', X{k, 1}, 'pairs', {X{k, 2}}, 'mode', 'keepL'); %#ok<AGROW>
    act(end + 1) = struct('name', ['half ' X{k, 1} ' (keep R)'], 'grp', X{k, 1}, 'pairs', {X{k, 2}}, 'mode', 'keepR'); %#ok<AGROW>
end
S1 = {'F1x', {'F1','F1_'}; 'DLa-DLb', {'DLa','DLb'}; 'DHa-DHb', {'DHa','DHb'}; 'PB-DLa', {'PB','DLa'}; 'DLb-PB_', {'DLb','PB_'}; 'PM-DHa', {'PM','DHa'}; 'DHb-PM_', {'DHb','PM_'}};
for k = 1:size(S1, 1), act(end + 1) = struct('name', ['-' S1{k, 1}], 'grp', S1{k, 1}, 'pairs', {S1{k, 2}}, 'mode', 'all'); end %#ok<AGROW>
cen = M.centreNames; r = EV(M); G = struct('step', 0, 'action', 'start', 'r', rmfield(r, {'gt'}), 'M0', M, 'tried', '');
fid = fopen(logf, 'a'); fprintf(fid, '%s start: m2 %.3f K %.1f pts2 %.3f ok %d\n', tag, r.mass2, r.K, r.pts2, r.ok); fclose(fid);
for step = 1:30
    best = []; bi = 0; bM = []; tried = '';
    for i = 1:numel(act)
        try, Mi = msRemove(M, act(i).pairs, act(i).mode); ri = EV(Mi); catch e, ri = r; ri.ok = false; ri.err = e.message; end
        why = ''; if ~ri.ok, if ~isempty(ri.err), why = 'err'; else, why = sprintf('f%d v%d%d%d z%d K%.0f b%.2f p%d', ri.fail, ri.views, ri.zeroModes, ri.K, ri.buck, ri.pickFail); end, end
        tried = [tried sprintf('%s: %s%s; ', act(i).name, sprintf('%.3f', ri.pts2 * ri.ok), why)]; %#ok<AGROW>
        if ri.ok && (isempty(best) || ri.pts2 > best.pts2), best = ri; bi = i; bM = Mi; end
    end
    if isempty(best), G(end).tried = tried; break, end
    a = act(bi); M = bM; r = best;
    G(end + 1) = struct('step', step, 'action', a.name, 'r', rmfield(r, {'gt'}), 'M0', M, 'tried', tried); %#ok<AGROW>
    fid = fopen(logf, 'a'); fprintf(fid, '%s step %d %s: tube %.3f hot %d m1 %.3f m2 %.3f K %.1f pts1 %.3f pts2 %.3f\n', tag, step, a.name, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2); fclose(fid);
    keep = ~strcmp({act.grp}, a.grp); rest = act(keep);
    if ~strcmp(a.mode, 'all')                                % one diagonal left: its removal stays available
        p = a.pairs; if strcmp(a.mode, 'keepR'), p = cellfun(@(s) fl(s, cen), p, 'uni', 0); end
        rest(end + 1) = struct('name', ['-' a.grp ' (last half)'], 'grp', a.grp, 'pairs', {p}, 'mode', 'all'); %#ok<AGROW>
    end
    act = rest; if isempty(act), break, end
end
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
