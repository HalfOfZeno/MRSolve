% mhbTabFix63d.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e055) - three tab fixes on r6.3d, tabCheck of the r6.3b pack, suite factors:
% (1) F05C rocker ears at +-31 mm from the bearing mid-point (gap 59 = boss 58 + 2 x 0.5 mm washers), plain 3 mm on BX-PU 31.75 x 2.108;
%     ear forces re-solved from the rocker statics with the bearings at +-31; lever h from BOTH the FE nodes and the issued skeleton nodes (cloud found h 31.3 / 33.9 from the skeleton vs e051 25.8 / 27.7);
% (2) front damper eye tab for the F05C eye: axis by the damper-eye rule (damper line x stand-off from BX-PU, X positive), fork gap 18, host BX-PU 31.75 x 2.108;
% (3) FLRAI with a 2.0 mm doubler on the front hoop (T 3.8.5), welded-saddle credit as the pack.
X5 = struct(); X5.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(X5.R0); addpath(fullfile(X5.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(X5.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(X5.R0, 'runs', '_dev', 'mhb'), '-begin');
addpath(fullfile(X5.R0, 'runs', '_dev', 'cadpack', 'tabs_r6p2'), '-begin'); addpath(fullfile(X5.R0, 'runs', '_dev', 'cadpack', 'tabs_r6p3b'), '-begin'); rehash path;
D = getfield(load(fullfile(X5.R0, 'runs', '_dev', 'frame2', 'r6p3d_final.mat')), 'r63d'); carX = D.car; LCn = D.cases; F = bfeBuild(D.Ms);
mat = struct('fy', 305, 'fyw', 180, 'fub', 800, 'fy0', 180); un = @(v) v / norm(v);
e = find(strcmp(F.lab, 'BX-PU')); fprintf('BX-PU elements found: %d\n', numel(e)); e = e(1); A0 = F.X(F.E(e, 1), :); B0 = F.X(F.E(e, 2), :); D0 = F.D(e); t0 = F.t(e);
fprintf('BX-PU in r6.3d FE: %g x %g | FE end nodes %s -> %s | skeleton BX [-383.9465 0 413.3675] PU_L [-188.6503 195.775 329.4826]\n', D0, t0, mat2str(A0, 7), mat2str(B0, 7));
T = tabPickupLoads(carX, LCn); sf = 1.5 * strcmp(T.kind, 'ggv') + 1.15 * strcmp(T.kind, 'design');
TP = T(strcmp(T.pickup, 'FBCP_L'), :); TD = T(strcmp(T.pickup, 'FDCP_L'), :); fP = sf(strcmp(T.pickup, 'FBCP_L')); fD = sf(strcmp(T.pickup, 'FDCP_L'));
c = hpToCorner(carX.geometry.hpFront, rankedParams(carX, 'front'), 'front'); RP = c.rocker.pushrod; RD = c.rocker.damper; eye = c.damper.chassis;
u = un(c.rocker.p2 - c.rocker.p1); pm = (c.rocker.p1 + c.rocker.p2) / 2; fprintf('F05C pivot %s axis %s eye %s RD %s\n', mat2str(pm, 7), mat2str(u, 4), mat2str(eye, 7), mat2str(RD, 7));
% (1) ear forces with bearings at +-31 (same statics as e051)
for off = [30 31]
    p1 = pm - off * u; p2 = pm + off * u; Lb = 2 * off; nC = height(TP); Ea = zeros(nC, 3); Eb = Ea;
    for k = 1:nC
        Rch = [TP.Fx(k) TP.Fy(k) TP.Fz(k)] * fP(k); Feye = [TD.Fx(k) TD.Fy(k) TD.Fz(k)] * fD(k); Fdr = -Feye; Fp = -Rch - Fdr;
        Mx = cross(RP - p1, Fp) + cross(RD - p1, Fdr); Rb = cross(u, Mx) / Lb; Ra = -(Fp + Fdr) - Rb; ax = (Ra + Rb) * u'; Ra = Ra - (Ra * u') * u + ax / 2 * u; Rb = Rb - (Rb * u') * u + ax / 2 * u;
        Ea(k, :) = -Ra; Eb(k, :) = -Rb;
    end
    fprintf('(1) bearings at +-%d: ear forces max %.0f / %.0f N\n', off, max(vecnorm(Ea, 2, 2)), max(vecnorm(Eb, 2, 2)));
    for geo = 1:2
        if geo == 1, a0 = A0; b0 = B0; gl = 'FE nodes'; else, a0 = [-383.9465 0 413.3675]; b0 = [-188.6503 195.775 329.4826]; gl = 'skeleton'; end
        dt = un(b0 - a0); E = {p1, Ea; p2, Eb};
        for j = 1:2
            X = E{j, 1}; s = max(0, min(norm(b0 - a0), (X - a0) * dt')); Fo = a0 + s * dt; nn = X - Fo; nn = un(nn - (nn * u') * u); h = norm(X - Fo) - D0 / 2;
            for Lf = [40 50 60]
                g = mat; g.u = u; g.n = nn; g.dt = dt; g.t = 3; g.d = 8; g.d0 = 8.2; g.e = 16; g.w = 32; g.Lf = Lf; g.h = h; g.z = 3; g.rc = 6.5; g.D0 = D0; g.t0 = 2.108; U = tabCheck(E{j, 2}, g);
                fprintf('    %-8s ear %d +-%d foot %d: h %.1f | host %.2f | bolt %.2f bearing %.2f tear %.2f net %.2f weld %.2f root %.2f\n', gl, j, off, Lf, h, U.host, U.bolt, U.bearing, U.tearout, U.net, U.weld, U.root);
            end
        end
    end
    if off == 31, X5.Ea = Ea; X5.Eb = Eb; X5.p = [p1; p2]; X5.u = u; end
end
% (2) front damper eye (skeleton BX-PU line, as the CAD)
a0 = [-383.9465 0 413.3675]; b0 = [-188.6503 195.775 329.4826]; dt = un(b0 - a0); V = [TD.Fx TD.Fy TD.Fz] .* fD;
s = max(0, min(norm(b0 - a0), (eye - a0) * dt')); Fo = a0 + s * dt; so = un(eye - Fo); dl = un(RD - eye);
ax = un(cross(dl, so)); if ax(1) < 0, ax = -ax; end; h = norm(eye - Fo) - D0 / 2; nn = un(so - (so * ax') * ax);
fprintf('(2) FDCP eye %s, foot %.1f mm from BX, h %.2f, axis %s (cloud: [0.4372 0.06 0.8974], h 21.44); design max %.0f N, axial share max %.3f\n', mat2str(eye, 7), s, h, mat2str(ax, 4), max(vecnorm(V, 2, 2)), max(abs(V * ax')) / max(vecnorm(V, 2, 2)));
for Lf = [30 40 50]
    g = mat; g.u = ax; g.n = nn; g.dt = dt; g.t = 3; g.d = 8; g.d0 = 8.2; g.e = 12; g.w = 24; g.Lf = Lf; g.h = h; g.z = 3; g.rc = 6.5; g.D0 = D0; g.t0 = 2.108; U = tabCheck(V / 2, g);
    fprintf('    t 3 w 24 foot %d: bolt %.2f bearing %.2f tear %.2f net %.2f weld %.2f root %.2f host %.2f\n', Lf, U.bolt, U.bearing, U.tearout, U.net, U.weld, U.root, U.host);
end
X5.fdcp = struct('eye', eye, 'axis', ax, 'n', nn, 'h', h, 'V', V);
% (3) FLRAI 2.0 mm doubler (variant runner of the pack, welded-saddle credit)
TABVAR = {}; TABPK = {'FLRAI'}; TABOPT = true; TABTD = 2.0;
try, run(fullfile(X5.R0, 'runs', '_dev', 'mhb', 'mhbTabsVar.m')); catch err, fprintf('FLRAI ERROR %s\n', err.message); end
save(fullfile(X5.R0, 'runs', '_dev', 'mhb', 'final', 'e055_tabfix.mat'), 'X5'); mrqStop = true;
