function [M, r, lg, cl] = msUpsweep(M, I, car5, LC5, opt, so, ko, cb, nSweep)
%MSUPSWEEP Mass study: one rung up instead of gusset PAIRS where that lowers tube + 0.080 kg per hot end.
% A trial is accepted only if msEval stays ok (strength, views, zero modes, K floor, buckling, pickup test), mass2 drops and
% the clearances stay not worse than the baseline map cb (msClear). First-improvement sweeps over the member rows.
cen = M.centreNames; lad = so.ladder; kgm = @(v) pi / 4 * (v(1)^2 - (v(1) - 2 * v(2))^2) * 7850e-6;
r = msEval(M, I, car5, LC5, opt, so); lg = {}; cl = msClear(r.Ms, I, ko, cb);
for sw = 1:nSweep
    ch = false; T = M.members;
    for i = 1:height(T)
        if ismember(T.cls{i}, {'plate', 'engine'}), continue, end
        labs = {[T.a{i} '-' T.b{i}]}; ns = 1;
        if strcmp(T.mirror{i}, 'y'), labs{2} = [fl(T.a{i}, cen) '-' fl(T.b{i}, cen)]; ns = 2; end
        g = r.gt; q = ismember(g.member, labs) & strcmp(g.status, 'gusset'); he = sum(g.hotEnds(q)); if he == 0, continue, end
        cur = r.Ms.members.tube{i}; k = find(strcmp(lad, cur)); if isempty(k) || k == numel(lad), continue, end
        nxt = lad{k + 1}; Lr = g.L(find(ismember(g.member, labs), 1));
        dT = (kgm(M.tubes.(nxt)) - kgm(M.tubes.(cur))) * Lr / 1000 * ns; if dT >= 0.080 * he, continue, end
        Mt = M; Mt.members.tube{i} = nxt; rt = msEval(Mt, I, car5, LC5, opt, so);
        if rt.ok && rt.mass2 < r.mass2 - 1e-6
            c2 = msClear(rt.Ms, I, ko, cb);
            if c2.ok
                lg{end + 1} = sprintf('%s %s>%s (m2 %.3f>%.3f, hot %d>%d, K %.0f)', labs{1}, cur, nxt, r.mass2, rt.mass2, r.hot, rt.hot, rt.K); %#ok<AGROW>
                M = Mt; r = rt; cl = c2; ch = true;
            else
                lg{end + 1} = sprintf('%s %s>%s REJECTED clearance %s', labs{1}, cur, nxt, c2.bad); %#ok<AGROW>
            end
        end
    end
    if ~ch, break, end
end
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
