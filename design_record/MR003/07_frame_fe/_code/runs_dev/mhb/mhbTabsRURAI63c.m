% mhbTabs63b_final.m (shadow script, run by queue job e013; doubler as a welded saddle, r6.2 needs tilt <= 14) - task 1: tabs r6.3b, option 2. Frame r6.3b host tubes (export model of r6.2 + PU-RK, RK-RK_ at 25.4 x 1.245). For each of the 8 wishbone pickup types:
% orientation A = r6.3 (bolt normal to the wishbone plane), B = r6.2 (bolt on the pivot axis); same loop as v003 (tabCheck, each plate on the tube it lands on).
% Where neither passes the host wall: lightest wrap-around doubler on the failing host tube(s), same checks (ASSUMPTION: t0,eff = sqrt(t0^2 + td^2), D0 + 2 td, lever h - td;
% plus the bare tube under a doubler of length foot + 30 mm). Writes runs\_dev\cadpack\tabs_r6p3b\.
S8 = struct(); S8.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; S8.TD = fullfile(S8.R0, 'runs\_dev\cadpack\tabs_r6p3'); S8.OD = fullfile(S8.R0, 'runs\_dev\cadpack\tabs_r6p3b'); if ~isfolder(S8.OD), mkdir(S8.OD); end
addpath(S8.TD, '-begin'); rehash;
u_S = load(fullfile(S8.R0, 'runs\_dev\cadpack\frame\r6p2_export_inputs.mat')); Me = u_S.Me; carN = u_S.carN;
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
r = isPair(Me, 'PU', 'RK') | isPair(Me, 'RK', 'RK_'); fprintf('r6.3b sizes: %d rows PU-RK / RK-RK_ %s -> C\n', nnz(r), strjoin(unique(Me.members.tube(r))', ',')); Me.members.tube(r) = {'C'}; Me.members = Me.members(~isPair(Me, 'PM', 'PT') & ~isPair(Me, 'PM_', 'PT_'), :); Me.members.tube(isPair(Me, 'CL', 'CU') | isPair(Me, 'CL', 'PB') | isPair(Me, 'DHb', 'PM_')) = {'B'}; Me.members.tube(isPair(Me, 'PL', 'PU')) = {'C'};
load(fullfile(S8.TD, 'tab_loads.mat'), 'TL'); u_g = load(fullfile(S8.TD, 'tab_geom.mat')); HP = u_g.HP; AXo = {u_g.AX, u_g.AX_r6p2}; u_o = load(fullfile(S8.TD, 'tab_design_r6p2_reference.mat')); Ro = u_o.R; u_v = load(fullfile(S8.TD, 'v002_design.mat')); GAP = u_v.GAP; MIS = u_v.MIS;
FR = bfeBuild(Me); [hpF, hpR] = carHardpoints(carN); un = @(v) v(:)' / norm(v); EA = FR.X(FR.E(:, 1), :); EB = FR.X(FR.E(:, 2), :); DD = FR.D(:);
fprintf('check: PU-RK in FR %gx%g, RK-RK_ %gx%g\n', FR.D(strcmp(FR.lab, 'PU-RK')), FR.t(strcmp(FR.lab, 'PU-RK')), FR.D(strcmp(FR.lab, 'RK-RK_')), FR.t(strcmp(FR.lab, 'RK-RK_')));
sfk = @(k) 1.5 * strcmp(k, 'ggv') + 1.15 * strcmp(k, 'design'); mat = struct('fy', 305, 'fyw', 180, 'fub', 800, 'fy0', 180); RE_ULT = 12384; WIN = [17.1 23]; RAY = 60; MISLIM = 14; TDL = [1.0 1.5 2.0 3.0]; LEXT = 15;
W = {'FL', hpF.lower; 'FU', hpF.upper; 'RL', hpR.lower; 'RU', hpR.upper}; JJ = struct();
for k = 1:4, JJ.([W{k, 1} 'FAI']) = W{k, 2}.ballJoint0(:)'; JJ.([W{k, 1} 'RAI']) = W{k, 2}.ballJoint0(:)'; end
C8 = {'RURAI'}; ck = {'bolt', 'bearing', 'tearout', 'net', 'weld', 'root'}; qq = -30:30; ORN = {'r6.3', 'r6.2'}; ONM = {'r6.3 (bolt normal to the wishbone plane)', 'r6.2 (bolt on the pivot axis)'};
RS = cell(8, 2, numel(TDL) + 1);
for k = 1:numel(C8)
    nm = C8{k}; p = HP.(nm); T = TL(strcmp(TL.pickup, [nm '_L']), :); sf = sfk(T.kind); V = [T.Fx T.Fy T.Fz] .* sf; [Fd, id] = max(T.F_N .* sf); o = Ro(strcmp({Ro.pickup}, nm)); e0 = find(strcmp(FR.lab, o.host), 1);
    for oo = 1:2
        u = un(AXo{oo}.(nm)); A0 = EA(e0, :); d0v = un(EB(e0, :) - A0); L0 = norm(EB(e0, :) - A0); ac = max(0, min(L0, (p - A0) * d0v')); n0 = p - (A0 + ac * d0v); n = un(n0 - (n0 * u') * u); s = cross(u, n);
        tilt = asind(abs(un(JJ.(nm) - p) * u')); if oo == 1, tilt = MIS.(nm); end
        dblE = []; for idb = 1:numel(TDL) + 1
            td = 0; if idb > 1, td = TDL(idb - 1); end
            t = 3; d = 8; eD = 1.5; Lf = 0; hist = '';
            for it = 1:30
                PL = struct('e', {}, 'h', {}, 'LfMax', {}, 'ang', {}, 'map', {}, 'g', {}, 'U', {}, 'sg', {}, 'td', {}, 'UB', {});
                for j = 1:2
                    sg = 3 - 2 * j; Cj = p + sg * (GAP / 2 + t / 2) * u; tau = nan(size(qq)); he = zeros(size(qq));
                    for iq = 1:numel(qq), [tau(iq), he(iq)] = tabFootRay(Cj + qq(iq) * s, -n, EA, EB, DD, 1); end
                    he(tau > RAY) = 0; tau(he == 0) = NaN; in = abs(qq) <= eD * d & he > 0; assert(any(in), 'a plate of %s meets no tube', nm);
                    ej = mode(he(in)); if nnz(he(in) == e0) >= 0.25 * nnz(abs(qq) <= eD * d), ej = e0; end
                    hc = tau(qq == 0); if isnan(hc) || he(qq == 0) ~= ej, hc = min(tau(in & he == ej)); end
                    PL(j).sg = sg; PL(j).e = ej; PL(j).h = hc; PL(j).map = he; PL(j).ang = acosd(min(abs(u * un(EB(ej, :) - EA(ej, :))'), 1)); PL(j).LfMax = 60; if PL(j).ang < 45, PL(j).LfMax = DD(ej); end
                    PL(j).td = td * any(dblE == ej);
                end
                for j = 1:2
                    ej = PL(j).e; tdj = PL(j).td; g = mat; g.u = u; g.n = n; g.dt = un(EB(ej, :) - EA(ej, :)); g.t = t; g.d = d; g.d0 = d + 0.2; g.e = eD * d; g.w = 2 * g.e; g.z = t; g.rc = 6.5 + 1.5 * (d == 10);
                    LfM = PL(j).LfMax + 2 * tdj * (PL(j).ang < 45); g.Lf = min(max(Lf, g.w), LfM); g.h = PL(j).h - tdj; g.D0 = DD(ej) + 2 * tdj; g.t0 = FR.t(ej) + tdj;
                    PL(j).g = g; PL(j).U = tabCheck(V / 2, g); PL(j).UB = [];
                    if false, gB = g; gB.D0 = DD(ej); gB.t0 = FR.t(ej); gB.h = PL(j).h; gB.Lf = g.Lf + 2 * LEXT; if PL(j).ang < 45, gB.Lf = max(gB.Lf, DD(ej)); end
                        UB = tabCheck(V / 2, gB); PL(j).UB = UB; PL(j).U.hostA = PL(j).U.host; PL(j).U.host = max(PL(j).U.host, UB.host); end
                end
                U = PL(1).U; for f = [ck {'host', 'PnMax', 'PsMax', 'PaMax', 'PrMax'}], U.(f{1}) = max(PL(1).U.(f{1}), PL(2).U.(f{1})); end
                v = cellfun(@(f) U.(f), ck);
                fw = arrayfun(@(P) max(P.U.weld, P.U.root) > 1, PL); fh = arrayfun(@(P) P.U.host > 1, PL); if all(v <= 1), F = find(fh); else, F = find(fw); end
                cand = unique([30 40 50 60 [PL(F).LfMax]]); nx = [];
                for c = cand, if any(arrayfun(@(P) min(max(c, P.g.w), P.LfMax) > P.g.Lf + 1e-9, PL(F))), nx = c; break, end, end
                if all(v <= 1), if U.host > 1 && ~isempty(nx), Lf = nx; hist = [hist sprintf('host wall %.2f -> foot %g; ', U.host, Lf)]; continue, end, break, end %#ok<*AGROW>
                if v(1) > 1, d = 10; hist = [hist sprintf('bolt %.2f -> M10; ', v(1))];
                elseif v(2) > 1, t = t + 1; hist = [hist sprintf('bearing %.2f -> t %d; ', v(2), t)];
                elseif v(3) > 1 || v(4) > 1, if eD < 2, eD = 2; hist = [hist sprintf('tear-out %.2f / net %.2f -> e/D 2.0; ', v(3), v(4))]; else, t = t + 1; hist = [hist sprintf('tear-out %.2f / net %.2f -> t %d; ', v(3), v(4), t)]; end
                elseif ~isempty(nx), Lf = nx; hist = [hist sprintf('weld %.2f / root %.2f -> foot %g; ', v(5), v(6), Lf)];
                else, t = t + 1; hist = [hist sprintf('weld %.2f / root %.2f -> t %d; ', v(5), v(6), t)]; end
            end
            [~, jg] = max([PL(1).U.host PL(2).U.host]); eg = PL(jg).e; Ag = EA(eg, :); dg = un(EB(eg, :) - Ag); Lg = norm(EB(eg, :) - Ag); ag = max(0, min(Lg, (p - Ag) * dg')); hAct = norm(p - Ag - ag * dg) - DD(eg) / 2;
            mD = 0; dbl = {}; for ej = reshape(unique([PL([PL.td] > 0).e]), 1, []), mD = mD + pi * (DD(ej) + td) * td * (max(arrayfun(@(P) P.g.Lf, PL([PL.e] == ej))) + 2 * LEXT) * 7.85e-6; dbl{end + 1} = FR.lab{ej}; end %#ok<NASGU>
            mP = sum(arrayfun(@(P) (P.g.Lf * (P.h + P.g.e) + 0.5 * pi * P.g.e ^ 2) * P.g.t * 7.85e-6, PL));
            R1 = struct('pickup', nm, 'orient', oo, 'td', td, 'dbl', {dbl}, 'mDbl', mD, 'mPlates', mP, 'u', u, 'n', n, 'p', p, 'PL', {PL}, 'U', U, 'v', v, 'hist', hist, 'pass', all(v <= 1) && U.host <= 1 && (oo == 1 || tilt <= MISLIM), 't', t, 'd', d, 'eD', eD, ...
                'Fd', Fd, 'dCase', T.('case'){id}, 'Fax', max(abs(V * u')), 'tilt', tilt, 'misOK', tilt <= MISLIM, 'hAct', hAct, 'inWin', hAct >= WIN(1) - 0.05 && hAct <= WIN(2) + 0.05, 'host', FR.lab{eg}, 'jg', jg, 'rodend', Fd / RE_ULT, 'node', o.node, 'Fraw', max(T.F_N), 'rawCase', T.('case'){find(T.F_N == max(T.F_N), 1)});
            RS{k, oo, idb} = R1;
            fprintf('%s %-5s td %.1f: t %d M%d e/D %.1f | %s | host %.2f%s | rod-end tilt %.1f deg (limit %d) | thrust %.0f N (%.0f %%) | dbl %s %.3f kg | %s\n', nm, char("A" + (oo - 1)), td, t, d, eD, num2str(v, '%.2f '), U.host, ...
                sprintf(' [%s %.2f / %s %.2f]', FR.lab{PL(1).e}, PL(1).U.host, FR.lab{PL(2).e}, PL(2).U.host), tilt, MISLIM, R1.Fax, 100 * R1.Fax / Fd, strjoin(dbl, '+'), mD, hist);
            if R1.pass, break, end
            if idb == 1, dblE = unique([PL(fh).e]); end
        end
    end
end
