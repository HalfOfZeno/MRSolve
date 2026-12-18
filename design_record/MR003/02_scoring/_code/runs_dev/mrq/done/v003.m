% v003 (r6.3 tab pack): final design of the eight wishbone pickup types with the bolt NORMAL TO THE WISHBONE PLANE + tabs.csv + plates csv + skeleton TAB rows.
% As v002 (same loads, same tabCheck, allowables, bolt, hole, window, upsizing order of u003; each plate checked on the tube it lands on), with:
% rays limited to 60 mm; the r6.2 host keeps its name when >= 25 % of the plate width lands on it; a longer foot is only tried when it lengthens a failing plate
% (candidates 30 40 50 60 and the full tube width of a transverse foot).
TD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3';
addpath('runs\_dev\frame', '-begin'); addpath('runs\_dev\frame2', '-begin'); addpath(TD, '-begin'); rehash;
u_S = load('runs\_dev\cadpack\frame\r6p2_export_inputs.mat'); Me = u_S.Me; carN = u_S.carN;
load(fullfile(TD, 'tab_loads.mat'), 'TL'); u_g = load(fullfile(TD, 'tab_geom.mat')); AX = u_g.AX; HP = u_g.HP; u_o = load(fullfile(TD, 'tab_design_r6p2_reference.mat')); Ro = u_o.R;
u_v = load(fullfile(TD, 'v002_design.mat')); AXn = u_v.AXn; MIS = u_v.MIS; GAP = u_v.GAP;
FR = bfeBuild(Me); [hpF, hpR] = carHardpoints(carN); un = @(v) v(:)' / norm(v); EA = FR.X(FR.E(:, 1), :); EB = FR.X(FR.E(:, 2), :); DD = FR.D(:);
sfk = @(k) 1.5 * strcmp(k, 'ggv') + 1.15 * strcmp(k, 'design'); mat = struct('fy', 305, 'fyw', 180, 'fub', 800, 'fy0', 180); RE_ULT = 12384; HEADR = 11.1; WIN = [17.1 23]; RAY = 60;
W = {'FL', hpF.lower; 'FU', hpF.upper; 'RL', hpR.lower; 'RU', hpR.upper}; ARM = struct();
for k = 1:4, A = W{k, 2}.legPoints(1, :); B = W{k, 2}.legPoints(2, :); J = W{k, 2}.ballJoint0(:)'; piv = un(B - A); ft = A + ((J - A) * piv') * piv; ARM.([W{k, 1} 'FAI']) = asind(25 / norm(J - ft)); ARM.([W{k, 1} 'RAI']) = ARM.([W{k, 1} 'FAI']); end
C8 = {'FLFAI', 'FLRAI', 'FUFAI', 'FURAI', 'RLFAI', 'RLRAI', 'RUFAI', 'RURAI'}; ck = {'bolt', 'bearing', 'tearout', 'net', 'weld', 'root'}; R3 = struct([]); qq = -30:30;
for k = 1:8
    nm = C8{k}; p = HP.(nm); u = AXn.(nm); T = TL(strcmp(TL.pickup, [nm '_L']), :); sf = sfk(T.kind); V = [T.Fx T.Fy T.Fz] .* sf;
    [Fraw, iraw] = max(T.F_N); [Fd, id] = max(T.F_N .* sf); o = Ro(strcmp({Ro.pickup}, nm)); e0 = find(strcmp(FR.lab, o.host), 1);
    A0 = EA(e0, :); d0v = un(EB(e0, :) - A0); L0 = norm(EB(e0, :) - A0); ac = max(0, min(L0, (p - A0) * d0v')); n0 = p - (A0 + ac * d0v);
    n = un(n0 - (n0 * u') * u); s = cross(u, n); ni = find(strcmp(FR.names, o.node), 1);
    t = 3; d = 8; eD = 1.5; Lf = 0; hist = '';
    for it = 1:24
        PL = struct('e', {}, 'h', {}, 'LfMax', {}, 'ang', {}, 'map', {}, 'tau', {}, 'g', {}, 'U', {}, 'sg', {});
        for j = 1:2
            sg = 3 - 2 * j; Cj = p + sg * (GAP / 2 + t / 2) * u; tau = nan(size(qq)); he = zeros(size(qq));
            for iq = 1:numel(qq), [tau(iq), he(iq)] = tabFootRay(Cj + qq(iq) * s, -n, EA, EB, DD, 1); end
            he(tau > RAY) = 0; tau(he == 0) = NaN; in = abs(qq) <= eD * d & he > 0; assert(any(in), 'a plate of %s meets no tube', nm);
            ej = mode(he(in)); if nnz(he(in) == e0) >= 0.25 * nnz(abs(qq) <= eD * d), ej = e0; end
            hc = tau(qq == 0); if isnan(hc) || he(qq == 0) ~= ej, hc = min(tau(in & he == ej)); end
            PL(j).sg = sg; PL(j).e = ej; PL(j).h = hc; PL(j).map = he; PL(j).tau = tau; PL(j).ang = acosd(min(abs(u * un(EB(ej, :) - EA(ej, :))'), 1)); PL(j).LfMax = 60; if PL(j).ang < 45, PL(j).LfMax = DD(ej); end
        end
        for j = 1:2
            ej = PL(j).e; g = mat; g.u = u; g.n = n; g.dt = un(EB(ej, :) - EA(ej, :)); g.t = t; g.d = d; g.d0 = d + 0.2; g.e = eD * d; g.w = 2 * g.e; g.Lf = min(max(Lf, g.w), PL(j).LfMax); g.h = PL(j).h; g.z = t;
            g.rc = 6.5 + 1.5 * (d == 10); g.D0 = DD(ej); g.t0 = FR.t(ej); PL(j).g = g; PL(j).U = tabCheck(V / 2, g);
        end
        U = PL(1).U; for f = [ck {'host', 'PnMax', 'PsMax', 'PaMax', 'PrMax'}], U.(f{1}) = max(PL(1).U.(f{1}), PL(2).U.(f{1})); end
        v = cellfun(@(f) U.(f), ck); if it == 1, U0 = U; v0 = v; end
        fw = arrayfun(@(P) max(P.U.weld, P.U.root) > 1, PL); fh = arrayfun(@(P) P.U.host > 1, PL); if all(v <= 1), F = find(fh); else, F = find(fw); end
        cand = unique([30 40 50 60 [PL(F).LfMax]]); nx = [];
        for c = cand, if any(arrayfun(@(P) min(max(c, P.g.w), P.LfMax) > P.g.Lf + 1e-9, PL(F))), nx = c; break, end, end
        if all(v <= 1)
            if U.host > 1 && ~isempty(nx), Lf = nx; hist = [hist sprintf('host wall %.2f -> foot %g; ', U.host, Lf)]; continue, end %#ok<*AGROW>
            break
        end
        if v(1) > 1, d = 10; hist = [hist sprintf('bolt %.2f -> M10; ', v(1))];
        elseif v(2) > 1, t = t + 1; hist = [hist sprintf('bearing %.2f -> t %d; ', v(2), t)];
        elseif v(3) > 1 || v(4) > 1, if eD < 2, eD = 2; hist = [hist sprintf('tear-out %.2f / net %.2f -> e/D 2.0; ', v(3), v(4))]; else, t = t + 1; hist = [hist sprintf('tear-out %.2f / net %.2f -> t %d; ', v(3), v(4), t)]; end
        elseif ~isempty(nx), Lf = nx; hist = [hist sprintf('weld %.2f / root %.2f -> foot %g; ', v(5), v(6), Lf)];
        else, t = t + 1; hist = [hist sprintf('weld %.2f / root %.2f -> t %d; ', v(5), v(6), t)]; end
    end
    [~, jg] = max([PL(1).U.host PL(2).U.host]); eg = PL(jg).e; g = PL(jg).g; Ag = EA(eg, :); dg = un(EB(eg, :) - Ag); Lg = norm(EB(eg, :) - Ag); ag = max(0, min(Lg, (p - Ag) * dg')); hAct = norm(p - Ag - ag * dg) - DD(eg) / 2;
    r = struct('pickup', nm, 'kind', 'RODEND', 'host', FR.lab{eg}, 'D0', DD(eg), 't0', FR.t(eg), 'node', o.node, 'aNode', norm(Ag + ag * dg - FR.X(ni, :)), 'h', hAct, 'hAct', hAct, 'u', u, 'n', n, 'p', p, 'g', g, 'U', U, 'U0', U0, 'v0', v0, 'v', v, 'hist', hist, ...
        'Fraw', Fraw, 'rawCase', T.('case'){iraw}, 'Fd', Fd, 'dCase', T.('case'){id}, 'Vd', V(id, :), 'Fax', max(abs(V * u')), 'pass', all(v <= 1), 'ang', PL(jg).ang, 'nTab', 2, 'earNote', '', 'eD', eD);
    r.inWin = hAct >= WIN(1) - 0.05 && hAct <= WIN(2) + 0.05; r.rodend = Fd / RE_ULT; r.elig = hAct >= HEADR + 3; r.good = r.pass && U.host <= 1; r.alt = ''; r.footType = PL(jg).U.footType; r.mis = MIS.(nm); r.arm = ARM.(nm); r.jg = jg;
    fprintf('\n%s t %d M%d e/D %.1f w %g | start [%s] host %.2f | final [%s] host %.2f rod end %.2f | thrust %.0f N = %.0f %% (r6.2 %.0f N = %.0f %%) | governing host %s (plate %+d) %s, radial stand-off %.1f (window %d), %.1f mm from node %s | %s\n', nm, t, d, eD, g.w, num2str(v0, '%.2f '), U0.host, num2str(v, '%.2f '), U.host, r.rodend, r.Fax, 100 * r.Fax / Fd, o.Fax, 100 * o.Fax / o.Fd, r.host, PL(jg).sg, r.footType, hAct, r.inWin, r.aNode, o.node, hist);
    pn = cell(1, 2);
    for j = 1:2
        P = PL(j); gj = P.g; Uj = P.U; he = P.map; rn = ''; i0 = 1; inF = abs(qq) <= gj.Lf / 2; cov = 100 * nnz(inF & he > 0) / nnz(inF); covh = 100 * nnz(inF & he == P.e) / nnz(inF);
        for iq = 2:numel(qq) + 1, if iq > numel(qq) || he(iq) ~= he(i0), lb = '-'; if he(i0) > 0, lb = FR.lab{he(i0)}; end, rn = [rn sprintf('%s %d..%d; ', lb, qq(i0), qq(iq - 1))]; i0 = iq; end, end
        g5 = gj; g5.fy0 = 305; U5 = tabCheck(V / 2, g5); g7 = gj; U7 = Uj; if P.ang >= 45, for c = 70:10:100, g7.Lf = c; U7 = tabCheck(V / 2, g7); if U7.host <= 1, break, end, end, end
        bet = min((GAP + 2 * gj.t) / gj.D0, 1); eta = min(gj.Lf / gj.D0, 4); N1p = gj.fy0 * gj.t0 ^ 2 * (4 + 20 * bet ^ 2) * (1 + 0.25 * eta); upair = 2 * Uj.PnMax / N1p + 2 * Uj.PsMax * gj.h / (gj.Lf * N1p);
        R_(j) = struct('sg', P.sg, 'host', FR.lab{P.e}, 'D0', gj.D0, 't0', gj.t0, 'type', Uj.footType, 'ang', P.ang, 'h', gj.h, 'Lf', gj.Lf, 'U', Uj, 'cov', cov, 'covHost', covh, 'map', rn, 'host305', U5.host, 'LfLong', g7.Lf, 'hostLong', U7.host, 'pairRHS', upair, 'C', p + P.sg * (GAP / 2 + gj.t / 2) * u);
        fprintf('   plate %+d: %-6s %gx%g %-12s (%2.0f deg) lever %.1f foot %g | %.2f %.2f %.2f %.2f %.2f %.2f host %.2f | Pn %.0f Ps %.0f Pa %.0f | on tubes over the foot %.0f %% (host %.0f %%) | 305: %.2f; foot %g: %.2f; RHS pair: %.2f | map: %s\n', P.sg, FR.lab{P.e}, gj.D0, gj.t0, Uj.footType, P.ang, gj.h, gj.Lf, ...
            Uj.bolt, Uj.bearing, Uj.tearout, Uj.net, Uj.weld, Uj.root, Uj.host, Uj.PnMax, Uj.PsMax, Uj.PaMax, cov, covh, U5.host, g7.Lf, U7.host, upair, rn);
        pn{j} = sprintf('plate %s on %s (%gx%g; %s; lever %.1f mm; foot %g; weld %.2f; root %.2f; host wall %.2f)', char(44 - P.sg), FR.lab{P.e}, gj.D0, gj.t0, Uj.footType, gj.h, gj.Lf, Uj.weld, Uj.root, Uj.host);
    end
    r.PLT = R_; fl = ''; Rg = R_(jg);
    if U.host > 1, fl = sprintf(' FLAG host wall %.2f with the welded 180 MPa (%.2f with 305; r6.2 %.2f): node detail needed.', U.host, Rg.host305, o.U.host); if Rg.hostLong <= 1 && Rg.LfLong > Rg.Lf, fl = [fl sprintf(' A %g mm foot (longer than the pack list) gives %.2f.', Rg.LfLong, Rg.hostLong)]; end, end
    if r.rodend > 1, fl = [fl sprintf(' MM-5 rating 12384 N exceeded at the design load (%.2f): next rod-end size.', r.rodend)]; end
    if ~r.inWin, fl = [fl sprintf(' Bolt centre %.1f mm from the host surface: outside the 17.1-23 window (point unchanged).', hAct)]; end
    r.note = sprintf('r6.3: bolt normal to the wishbone plane (r6.2: on the pivot axis); plates above (+) and below (-) the rod end; %.2f mm between them; %s; %s. Thrust along the bolt max %.0f N = %.0f %% of the design load (r6.2 %.0f N = %.0f %%). Rod end leaves the plate plane by max %.1f deg over +-25 mm travel; housing tilt = arm angle +-%.1f deg (limit 14). r6.2 tab: %s %s; t %d; w %g; foot %g; host wall %.2f.%s', ...
        GAP, pn{1}, pn{2}, r.Fax, 100 * r.Fax / Fd, o.Fax, 100 * o.Fax / o.Fd, r.mis, r.arm, o.host, o.U.footType, o.g.t, o.g.w, o.g.Lf, o.U.host, fl);
    if isempty(R3), R3 = r; else, R3(end + 1) = r; end
end
% ---- tabs.csv (same columns; the 12 other rows are the r6.2 lines), plates csv, skeleton
Lo = readlines(fullfile(TD, 'tabs_r6p2_reference.csv')); q = @(s) ['"' strrep(s, '"', '''') '"']; fid = fopen(fullfile(TD, 'tabs.csv'), 'w'); fprintf(fid, '%s\n', Lo(1));
fp = fopen(fullfile(TD, 'tabs_plates.csv'), 'w'); fprintf(fp, 'pickup,side,plate,host_tube,host_OD_mm,host_wall_mm,foot_type,lever_mm,foot_len_mm,tab_t_mm,width_mm,u_bolt,u_bearing,u_tearout,u_net,u_weld,u_root,u_host,foot_on_tubes_pct,foot_on_host_pct,u_host_fy305,u_pair_RHS_assumption,cx,cy,cz,nx,ny,nz,ax,ay,az\n');
for i = 1:numel(R3)
    r = R3(i); g = r.g; U = r.U; st = 'OK default'; if ~isempty(r.hist), st = 'OK upsized'; end; if U.host > 1, st = 'FLAG host wall'; end; if r.rodend > 1, st = [st ' + rod end']; end
    for sd = {'L', 1; 'R', -1}'
        m = [1 sd{2} 1]; ht = r.host; if sd{2} < 0, ht = [ht ' (mirror)']; end
        fprintf(fid, '%s,%s,%s,%s,%s,%g,%g,%s,%.1f,%.1f,%d,M%d 8.8,%.1f,%g,%g,%g,%.2f,%g,%g,%d,%.0f,%s,%.0f,%s,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%s,%s,%s\n', ...
            r.pickup, sd{1}, r.kind, [r.node '_' sd{1}], ht, r.D0, r.t0, r.footType, r.aNode, r.hAct, r.inWin, g.d, g.d0, g.t, g.w, g.e, g.e / g.d, g.Lf, g.z, r.nTab, r.Fraw, q(r.rawCase), r.Fd, q(r.dCase), r.Fax, ...
            U.bolt, U.bearing, U.tearout, U.net, U.weld, U.root, U.host, r.rodend, r.u .* m, r.p .* m, st, q(strtrim(r.hist)), q(r.note));
        for j = 1:2, P = r.PLT(j); ht = P.host; if sd{2} < 0, ht = [ht ' (mirror)']; end
            fprintf(fp, '%s,%s,%s,%s,%g,%g,%s,%.1f,%g,%g,%g,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', r.pickup, sd{1}, char(44 - P.sg), ht, P.D0, P.t0, P.type, P.h, P.Lf, g.t, g.w, P.U.bolt, P.U.bearing, P.U.tearout, P.U.net, P.U.weld, P.U.root, P.U.host, P.cov, P.covHost, P.host305, P.pairRHS, P.C .* m, r.n .* m, r.u .* m);
        end
    end
end
keep = Lo(~startsWith(Lo, C8 + ",") & strlength(Lo) > 0); keep = keep(2:end); fprintf(fid, '%s\n', keep); fclose(fid); fclose(fp);
T = readtable(fullfile(TD, 'tabs.csv'), 'TextType', 'string', 'Delimiter', ','); To = readtable(fullfile(TD, 'tabs_r6p2_reference.csv'), 'TextType', 'string', 'Delimiter', ',');
fprintf('\ntabs.csv %d x %d (r6.2 %d x %d); same header %d; same pickup / side order %d; rows 17-28 identical to r6.2: %d; x y z unchanged on all rows: %d\n', size(T), size(To), isequal(T.Properties.VariableNames, To.Properties.VariableNames), isequal(T.pickup, To.pickup) && isequal(T.side, To.side), isequal(T(17:28, :), To(17:28, :)), max(abs([T.x - To.x; T.y - To.y; T.z - To.z])) == 0);
S = readlines(fullfile(TD, 'MR003_frame_r6p2_skeleton.csv')); it = find(startsWith(S, "TAB,")); nch = 0;
for i = it'
    f = split(S(i), ","); pk = extractBefore(f(2), strlength(f(2)) - 1); k = find(strcmp(C8, pk)); if isempty(k), continue, end
    a = R3(k).u .* [1 1 - 2 * endsWith(f(2), "_R") 1]; f(4) = sprintf('%.4g', a(1)); f(5) = sprintf('%.4g', a(2)); f(6) = sprintf('%.4g', a(3)); S(i) = join(f, ","); nch = nch + 1;
end
im = find(startsWith(S, "META,tabs,")); S(im) = S(im) + "; r6.3 tabs (20 Nov 2026): the 16 wishbone TAB axes are the unit normal of the wishbone plane (through the two inboard pickups and the ball joint; Z positive) = bolt normal to the wishbone plane; pickup points; foot nodes and LOAD_N unchanged; see runs/_dev/cadpack/tabs_r6p3";
writelines(S, fullfile(TD, 'MR003_frame_r6p2_tabsr6p3_skeleton.csv')); writelines(S(it), fullfile(TD, 'skeleton_TAB_rows_r6p3.csv'));
fprintf('skeleton: %d TAB rows, %d re-oriented; lines changed against the r6.2 skeleton: %d\n', numel(it), nch, nnz(S ~= readlines(fullfile(TD, 'MR003_frame_r6p2_skeleton.csv')))); disp(S(it(1:16)));
R = [rmfield(R3, {'footType', 'mis', 'arm', 'jg', 'PLT', 'note'}) Ro(9:end)]; RACK = u_o.RACK; EAR = u_o.EAR; save(fullfile(TD, 'tab_design.mat'), 'R', 'R3', 'RACK', 'mat', 'EAR', 'GAP');
AX_r6p2 = AX; AX = AXn; save(fullfile(TD, 'tab_geom.mat'), 'AX', 'HP', 'AX_r6p2');
for f = {'v001', 'v002', 'v003'}, s1 = fullfile('runs\_dev\mrq\done', [f{1} '.m']); if isfile(s1), copyfile(s1, fullfile(TD, 'jobs', [f{1} '.m'])); end, s2 = fullfile('runs\_dev\mrq\out', [f{1} '.txt']); if isfile(s2), copyfile(s2, fullfile(TD, 'jobs', [f{1} '.txt'])); end, end
