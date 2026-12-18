% v002 (r6.3 tab pack): the eight wishbone pickup types with the bolt NORMAL TO THE WISHBONE PLANE. Same loads (tab_loads.mat of r6.2), same tabCheck,
% same allowables / bolt / hole / window and the same upsizing order as u003. New: each of the two plates is checked on the tube it really lands on
% (ray from the plate centre line along the stand-off direction), with its own lever h.
TD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\tabs_r6p3';
addpath('runs\_dev\frame', '-begin'); addpath('runs\_dev\frame2', '-begin'); addpath(TD, '-begin'); rehash;
u_S = load('runs\_dev\cadpack\frame\r6p2_export_inputs.mat'); r62 = u_S.r62; Me = u_S.Me; carN = u_S.carN;
load(fullfile(TD, 'tab_loads.mat'), 'TL'); u_g = load(fullfile(TD, 'tab_geom.mat')); AX = u_g.AX; HP = u_g.HP; u_o = load(fullfile(TD, 'tab_design_r6p2_reference.mat')); Ro = u_o.R;
FR = bfeBuild(Me); [hpF, hpR] = carHardpoints(carN); un = @(v) v(:)' / norm(v); EA = FR.X(FR.E(:, 1), :); EB = FR.X(FR.E(:, 2), :); DD = FR.D(:); nE = size(EA, 1);
sfk = @(k) 1.5 * strcmp(k, 'ggv') + 1.15 * strcmp(k, 'design'); rot = @(v, k, th) v * cos(th) + cross(k, v) * sin(th) + k * (k * v') * (1 - cos(th));
mat = struct('fy', 305, 'fyw', 180, 'fub', 800, 'fy0', 180); RE_ULT = 12384; HEADR = 11.1; WIN = [17.1 23];
GAP = 11.1125 + 2 * max(0, 22.225 / 2 * sind(14) - (11.1125 - 8.7376) / 2); fprintf('gap between the plates (MM-5 stack, 14 deg, as tabs.py r6.2): %.3f mm\n', GAP);
% ---- new axes + misalignment through +-25 mm travel
W = {'FL', hpF.lower; 'FU', hpF.upper; 'RL', hpR.lower; 'RU', hpR.upper}; AXn = AX; MIS = struct(); MISo = struct();
for k = 1:4
    A = W{k, 2}.legPoints(1, :); B = W{k, 2}.legPoints(2, :); J = W{k, 2}.ballJoint0(:)'; nW = un(cross(B - A, J - A)); if nW(3) < 0, nW = -nW; end
    piv = un(B - A); ft = A + ((J - A) * piv') * piv; Lp = norm(J - ft); th = asin(25 / Lp);
    assert(norm(A - HP.([W{k, 1} 'FAI'])) < 1e-9 && norm(B - HP.([W{k, 1} 'RAI'])) < 1e-9);
    for q = {'FAI', A; 'RAI', B}'
        nm = [W{k, 1} q{1}]; AXn.(nm) = nW; m = 0; mo = 0;
        for a = linspace(-th, th, 41), lg = un(ft + rot(J - ft, piv, a) - q{2}); m = max(m, asind(abs(lg * nW'))); mo = max(mo, asind(abs(lg * AX.(nm)'))); end
        MIS.(nm) = m; MISo.(nm) = mo;
        fprintf('%s new axis [%.4f %.4f %.4f] (r6.2 [%.4f %.4f %.4f]); arm +-%.2f deg for +-25 mm at the ball joint (lever %.1f); rod end out of the plate plane: new max %.2f deg, r6.2 axis max %.2f deg (at ride %.2f)\n', nm, nW, AX.(nm), rad2deg(th), Lp, m, mo, asind(abs(un(J - q{2}) * AX.(nm)')));
    end
end
% ---- design
C8 = {'FLFAI', 'FLRAI', 'FUFAI', 'FURAI', 'RLFAI', 'RLRAI', 'RUFAI', 'RURAI'}; ck = {'bolt', 'bearing', 'tearout', 'net', 'weld', 'root'}; R3 = struct([]); qq = -30:30;
for k = 1:8
    nm = C8{k}; p = HP.(nm); u = AXn.(nm); T = TL(strcmp(TL.pickup, [nm '_L']), :); sf = sfk(T.kind); V = [T.Fx T.Fy T.Fz] .* sf;
    [Fraw, iraw] = max(T.F_N); [Fd, id] = max(T.F_N .* sf); o = Ro(strcmp({Ro.pickup}, nm)); e0 = find(strcmp(FR.lab, o.host), 1);
    A0 = EA(e0, :); d0v = un(EB(e0, :) - A0); L0 = norm(EB(e0, :) - A0); ac = max(0, min(L0, (p - A0) * d0v')); c0 = A0 + ac * d0v; n0 = p - c0;
    n = un(n0 - (n0 * u') * u); s = cross(u, n); ni = find(strcmp(FR.names, o.node), 1);
    fprintf('\n=== %s: design %.0f N; stand-off from the r6.2 foot point (on %s, %.1f mm from node %s) [%.3f %.3f %.3f] is %.1f deg out of the new plate plane; in-plane n [%.3f %.3f %.3f], s [%.3f %.3f %.3f]\n', nm, Fd, o.host, o.aNode, o.node, un(n0), asind(abs(un(n0) * u')), n, s);
    t = 3; d = 8; eD = 1.5; Lf = 0; hist = '';
    for it = 1:20
        PL = struct('e', {}, 'h', {}, 'LfMax', {}, 'ang', {}, 'map', {}, 'faces', {}, 'g', {}, 'U', {}, 'sg', {});
        for j = 1:2
            sg = 3 - 2 * j; Cj = p + sg * (GAP / 2 + t / 2) * u; tau = nan(size(qq)); he = zeros(size(qq));
            for iq = 1:numel(qq), [tau(iq), he(iq)] = tabFootRay(Cj + qq(iq) * s, -n, EA, EB, DD, 1); end
            wd = max(2 * eD * d, Lf); in = abs(qq) <= wd / 2 & he > 0; ej = 0; if any(in), ej = mode(he(in)); end
            hc = tau(qq == 0); if isnan(hc) || he(qq == 0) ~= ej, hc = min(tau(in & he == ej)); end
            [t1, e1] = tabFootRay(Cj + sg * t / 2 * u, -n, EA, EB, DD, 1); [t2, e2] = tabFootRay(Cj - sg * t / 2 * u, -n, EA, EB, DD, 1);
            PL(j).sg = sg; PL(j).e = ej; PL(j).h = hc; PL(j).map = he; PL(j).faces = [e2 t2 e1 t1];
            if ej > 0, dtj = un(EB(ej, :) - EA(ej, :)); PL(j).ang = acosd(min(abs(u * dtj'), 1)); if PL(j).ang < 45, PL(j).LfMax = DD(ej); else, PL(j).LfMax = 60; end, end
        end
        assert(PL(1).e > 0 && PL(2).e > 0, 'a plate of %s meets no tube', nm);
        for j = 1:2
            ej = PL(j).e; g = mat; g.u = u; g.n = n; g.dt = un(EB(ej, :) - EA(ej, :)); g.t = t; g.d = d; g.d0 = d + 0.2; g.e = eD * d; g.w = 2 * g.e; g.Lf = min(max(Lf, g.w), PL(j).LfMax); g.h = PL(j).h; g.z = t;
            g.rc = 6.5 + 1.5 * (d == 10); g.D0 = DD(ej); g.t0 = FR.t(ej); PL(j).g = g; PL(j).U = tabCheck(V / 2, g);
        end
        U = PL(1).U; for f = [ck {'host', 'PnMax', 'PsMax', 'PaMax', 'PrMax'}], U.(f{1}) = max(PL(1).U.(f{1}), PL(2).U.(f{1})); end
        v = cellfun(@(f) U.(f), ck); if it == 1, U0 = U; v0 = v; end
        Lfc = max(PL(1).g.Lf, PL(2).g.Lf); nx = [30 40 50 60]; nx = nx(nx > Lfc & nx <= max(PL(1).LfMax, PL(2).LfMax));
        if all(v <= 1)
            if U.host > 1 && ~isempty(nx), Lf = nx(1); hist = [hist sprintf('host wall %.2f -> foot %d; ', U.host, Lf)]; continue, end %#ok<*AGROW>
            break
        end
        if v(1) > 1, d = 10; hist = [hist sprintf('bolt %.2f -> M10; ', v(1))];
        elseif v(2) > 1, t = t + 1; hist = [hist sprintf('bearing %.2f -> t %d; ', v(2), t)];
        elseif v(3) > 1 || v(4) > 1, if eD < 2, eD = 2; hist = [hist sprintf('tear-out %.2f / net %.2f -> e/D 2.0; ', v(3), v(4))]; else, t = t + 1; hist = [hist sprintf('tear-out %.2f / net %.2f -> t %d; ', v(3), v(4), t)]; end
        elseif ~isempty(nx), Lf = nx(1); hist = [hist sprintf('weld %.2f / root %.2f -> foot %d; ', v(5), v(6), Lf)];
        else, t = t + 1; hist = [hist sprintf('weld %.2f / root %.2f -> t %d; ', v(5), v(6), t)]; end
    end
    [~, jg] = max([PL(1).U.host PL(2).U.host]); eg = PL(jg).e; g = PL(jg).g; Ag = EA(eg, :); dg = un(EB(eg, :) - Ag); Lg = norm(EB(eg, :) - Ag); ag = max(0, min(Lg, (p - Ag) * dg')); hAct = norm(p - Ag - ag * dg) - DD(eg) / 2;
    r = struct('pickup', nm, 'kind', 'RODEND', 'host', FR.lab{eg}, 'D0', DD(eg), 't0', FR.t(eg), 'node', o.node, 'aNode', norm(Ag + ag * dg - FR.X(ni, :)), 'h', hAct, 'hAct', hAct, 'u', u, 'n', n, 'p', p, 'g', g, 'U', U, 'U0', U0, 'v0', v0, 'v', v, 'hist', hist, ...
        'Fraw', Fraw, 'rawCase', T.('case'){iraw}, 'Fd', Fd, 'dCase', T.('case'){id}, 'Vd', V(id, :), 'Fax', max(abs(V * u')), 'pass', all(v <= 1), 'ang', PL(jg).ang, 'nTab', 2, 'earNote', '', 'eD', eD);
    r.inWin = hAct >= WIN(1) - 0.05 && hAct <= WIN(2) + 0.05; r.rodend = Fd / RE_ULT; r.elig = hAct >= HEADR + 3; r.good = r.pass && U.host <= 1; r.alt = ''; r.PL = PL; r.footType = PL(jg).U.footType; r.mis = MIS.(nm);
    fprintf('%s FINAL t %d M%d e/D %.1f w %g | start [%s] host %.2f | final [%s] host %.2f | thrust max %.0f N = %.0f %% of the design load (r6.2 %.0f N = %.0f %%); at the governing case %.0f %% | pass %d good %d | radial stand-off to the governing host %.1f (in window %d) | %s\n', nm, t, d, eD, g.w, num2str(v0, '%.2f '), U0.host, num2str(v, '%.2f '), U.host, r.Fax, 100 * r.Fax / Fd, o.Fax, 100 * o.Fax / o.Fd, 100 * abs(r.Vd * u') / Fd, r.pass, r.good, hAct, r.inWin, hist);
    fprintf('   r6.2: host %s %s t %d w %g foot %g [%s] host %.2f rod end %.2f\n', o.host, o.U.footType, o.g.t, o.g.w, o.g.Lf, num2str(o.v, '%.2f '), o.U.host, o.rodend);
    for j = 1:2
        P = PL(j); gj = P.g; Uj = P.U; he = P.map; rn = ''; i0 = 1;
        for iq = 2:numel(qq) + 1, if iq > numel(qq) || he(iq) ~= he(i0), lb = '-'; if he(i0) > 0, lb = FR.lab{he(i0)}; end, rn = [rn sprintf('%s %d..%d; ', lb, qq(i0), qq(iq - 1))]; i0 = iq; end, end
        fl = {'-', '-'}; if P.faces(1) > 0, fl{1} = FR.lab{P.faces(1)}; end, if P.faces(3) > 0, fl{2} = FR.lab{P.faces(3)}; end
        % information: unwelded wall; the pair as an RHS-type branch (EN 1993-1-8 Table 7.4; ASSUMPTION, not the pack check); foot at 4 D0
        g5 = gj; g5.fy0 = 305; U5 = tabCheck(V / 2, g5); g4 = gj; if P.ang >= 45, g4.Lf = 4 * gj.D0; end; U4 = tabCheck(V / 2, g4);
        bet = min((GAP + 2 * gj.t) / gj.D0, 1); eta = min(gj.Lf / gj.D0, 4); N1p = gj.fy0 * gj.t0 ^ 2 * (4 + 20 * bet ^ 2) * (1 + 0.25 * eta); upair = max(2 * Uj.PnMax / N1p + 2 * Uj.PsMax * gj.h / (gj.Lf * N1p));
        fprintf('   plate %+d: host %-7s %gx%g %-12s (axis to tube %2.0f deg) lever h %.1f foot %g | bolt %.2f bearing %.2f tear-out %.2f net %.2f weld %.2f root %.2f host %.2f | Pn %.0f Ps %.0f Pa %.0f | faces inner/outer on %s (%.1f) / %s (%.1f) | foot map (mm along s): %s\n', ...
            P.sg, FR.lab{P.e}, gj.D0, gj.t0, Uj.footType, P.ang, gj.h, gj.Lf, Uj.bolt, Uj.bearing, Uj.tearout, Uj.net, Uj.weld, Uj.root, Uj.host, Uj.PnMax, Uj.PsMax, Uj.PaMax, fl{1}, P.faces(2), fl{2}, P.faces(4), rn);
        fprintf('            info: host with fy0 305: %.2f | foot 4 D0 = %.0f mm: host %.2f | pair as RHS-type branch (beta %.2f, eta %.2f; assumption): %.2f\n', U5.host, g4.Lf, U4.host, bet, eta, upair);
    end
    if isempty(R3), R3 = r; else, R3(end + 1) = r; end
end
save(fullfile(TD, 'v002_design.mat'), 'R3', 'AXn', 'MIS', 'MISo', 'GAP', 'mat');
