function FM = frameMacroModel(V, opts)
%FRAMEMACROMODEL The MR00x tube frame exactly as MR002_build_car_D.bas draws it (4 Nov 2026, MR004), as a 3-D beam
% model for structural analysis and member sizing: every tube the macro sketches (OPT_* switches honoured), the hoop
% bends as polylines, nodes wherever tubes meet or cross, and the suspension / engine / diff load points split into the
% tubes they sit on.
%
%   FM = frameMacroModel(V)          V: the CAD variable set - a struct of NAME -> value, a {name, value} cell (the
%                                    out.vars of cad/exportFrameVariables) or a variable-file path
%   FM = frameMacroModel(V, opts)    opts.arcSegments (default 4 per hoop bend)
%   FM.X        nodes (n x 3, mm, car frame)
%   FM.E        elements (m x 2 node indices)
%   FM.elMember element -> member index (a member = one tube as cut and welded: one macro line, or a whole bent hoop)
%   FM.members  table: name, role, application, ruleClass, pair, side, length_mm, mandatory, removable
%   FM.loadNode struct: load-point name -> node index (tab foot on its tube); FM.loadPoint the hardpoint, FM.loadFoot the foot
%   FM.V        the variable struct
% ROLES and the rule class each needs (FS 2027 T 3.2.1 Table 2 by default since MR005; FSAE 2027 F.3.2.1 / F.3.4.1 with
% opts.ruleset 'FSAE2027'):
%   'hoop'       Front / Main Hoop, shoulder-harness bar            A  (2.0 mm wall, 173 mm2, 11320 mm4)
%   'impact'     front bulkhead, SIS, FH / MH braces, harness att.   B  (1.2 mm, 119 mm2 FS (114 FSAE), 8509 mm4)
%   'support'    FBHS, MH bracing supports                          C  (1.2 mm, 91 mm2, 6695 mm4)
%                (harness-bar bracing: C under FSAE F.3.2.1.l; under FS it carries restraint load into the primary structure,
%                T 1.1.12 / T 5.3.1 -> 'impact' = B, "driver's restraint harness attachment", Table 2 row 2)
%   'structural' other tubes the frame keeps as structure            C
%   'mount'      pickup posts, rack / rocker / damper laterals, engine runs, toe-link post, HR bars: no rule requires
%                them (FSAE F.3.3, FS T 3.2.5 non-structural allowed) - sized by load only
%   'engine'     the CBR600RR crankcase as a stiff tie between its four lugs (not a tube: no mass, not sized)
% Teaching note: the rules size the PRIMARY structure for crash and rollover (a class per application); everything
% else on a tube frame is there to carry the suspension and the engine, and only the loads can size it.
if nargin < 2 || isempty(opts), opts = struct(); end
V = toStruct(V); nArc = getfield_or(opts, 'arcSegments', 4);
isFS = ~strcmpi(getfield_or(opts, 'ruleset', 'FS2027'), 'FSAE2027');
G = @(n) V.(n); GO = @(n, d) getOpt(V, n, d);
seg = struct('a', {}, 'b', {}, 'role', {}, 'app', {}, 'mand', {}, 'grp', {});
    function add(a, b, name, role, app, mand)   % one tube per side (mirrored)
        if norm(a - b) < 0.01, return, end
        seg(end + 1) = struct('a', a, 'b', b, 'role', role, 'app', app, 'mand', mand, 'grp', [name '_L']);
        seg(end + 1) = struct('a', a .* [1 -1 1], 'b', b .* [1 -1 1], 'role', role, 'app', app, 'mand', mand, 'grp', [name '_R']);
    end
    function one(a, b, name, role, app, mand)   % a single tube (hoop segment, engine tie)
        if norm(a - b) < 0.01, return, end
        seg(end + 1) = struct('a', a, 'b', b, 'role', role, 'app', app, 'mand', mand, 'grp', name);
    end
    function lat(x, y, z, name, role, app, mand)  % full-width lateral
        one([x y z], [x -y z], name, role, app, mand);
    end
lerp = @(a, b, t) a + (b - a) * t; yAt = @(x, x0, y0, x1, y1) y0 + (y1 - y0) * (x - x0) / (x1 - x0);
% ---------------- front bulkhead (Size B, F.3.2.1.a) ----------------
bx = G('BH_X'); bhy = G('BH_Y'); z0 = G('BH_Z0'); z1 = G('BH_Z1');
add([bx bhy z0], [bx bhy z1], 'bulkhead side', 'impact', 'F.3.2.1.a front bulkhead', true);
lat(bx, bhy, z1, 'bulkhead top', 'impact', 'F.3.2.1.a front bulkhead', true);
lat(bx, bhy, z0, 'bulkhead bottom', 'impact', 'F.3.2.1.a front bulkhead', true);
% ---------------- Front Hoop (Size A): legs, bends, top - one continuous tube ----------------
fx = G('FH_X'); fy = G('FH_Y'); fz0 = G('FH_BASE_Z'); ft = G('FH_ZTOP'); fr = G('FH_R');
yc = fy - fr; zc = ft - fr; fhbz = G('FHB_Z');
thB = asin(min(max((fhbz - zc) / fr, 0), 1));
th = unique(sort([linspace(0, pi / 2, nArc + 1), thB]));             % a vertex where the FH brace lands
for s = [1 -1]
    one([fx s * fy fz0], [fx s * fy zc], 'Front Hoop', 'hoop', 'F.3.2.1.c Front Hoop', true);
    pts = [fx * ones(numel(th), 1), s * (yc + fr * cos(th(:))), zc + fr * sin(th(:))];
    for k = 1:numel(th) - 1, one(pts(k, :), pts(k + 1, :), 'Front Hoop', 'hoop', 'F.3.2.1.c Front Hoop', true); end
end
one([fx yc ft], [fx -yc ft], 'Front Hoop', 'hoop', 'F.3.2.1.c Front Hoop', true);
fhby = yc + sqrt(max(fr^2 - (fhbz - zc)^2, 0));
% ---------------- Main Hoop (Size A): leaned plane, taper, bend, top - one continuous tube ----------------
mhx0 = G('MH_X'); mhy = G('MH_Y'); mz0 = G('MH_BASE_Z'); mzt = G('MH_ZTAPER'); myb = G('MH_YBEND'); mzb = G('MH_ZBEND'); mr = G('MH_R');
lean = deg2rad(GO('MH_LEAN', 0)); cl = cos(lean);
MHXf = @(z) mhx0 + (z - mz0) * tan(lean);
MHYf = @(z) (z <= mzt) * mhy + (z > mzt) * (mhy - (mhy - myb) * (z - mzt) / (mzb - mzt));
MHP = @(y, ws) [mhx0 + ws * sin(lean), y, mz0 + ws * cos(lean)];
wst = (mzt - mz0) / cl; wsb = (mzb - mz0) / cl;
ul = hypot(mhy - myb, wsb - wst); uy = -(mhy - myb) / ul; uz = (wsb - wst) / ul;
cth = -uy; thM = acos(cth); ny = -1 - cth * uy; nz = -cth * uz; nl = hypot(ny, nz); ny = ny / nl; nz = nz / nl;
p2y = myb + mr * (sin(thM) * uy + (1 - cth) * ny); p2w = wsb + mr * (sin(thM) * uz + (1 - cth) * nz);
ph = linspace(0, thM, nArc + 1);
for s = [1 -1]
    one(MHP(s * mhy, 0), MHP(s * mhy, wst), 'Main Hoop', 'hoop', 'F.3.2.1.g Main Hoop', true);
    one(MHP(s * mhy, wst), MHP(s * myb, wsb), 'Main Hoop', 'hoop', 'F.3.2.1.g Main Hoop', true);
    pts = zeros(numel(ph), 3);
    for k = 1:numel(ph)
        yy = myb + mr * (sin(ph(k)) * uy + (1 - cos(ph(k))) * ny); ww = wsb + mr * (sin(ph(k)) * uz + (1 - cos(ph(k))) * nz);
        pts(k, :) = MHP(s * yy, ww);
    end
    for k = 1:numel(ph) - 1, one(pts(k, :), pts(k + 1, :), 'Main Hoop', 'hoop', 'F.3.2.1.g Main Hoop', true); end
end
one(MHP(p2y, p2w), MHP(-p2y, p2w), 'Main Hoop', 'hoop', 'F.3.2.1.g Main Hoop', true);
% ---------------- nodes the tubes use ----------------
px = G('POST_X'); py = G('POST_Y'); pzt = G('POST_ZTOP'); sisz = G('SIS_LO_Z');
uf = GO('USIS_F_Z', max(GO('FURAI_Z', 0), GO('USIS_MIN_Z', 0))); ur = G('RUFAI_Z'); f7 = G('FLRAI_Z');
BT = [bx bhy z1]; BB = [bx bhy z0]; F1 = [fx fy fz0]; F7 = [fx fy f7]; F8 = [fx fy uf];
M1 = [MHXf(sisz) mhy sisz]; M8 = [MHXf(ur) mhy ur]; PB = [px py sisz]; PT = [px py pzt];
FUp = [fx fy GO('FUP_Z', uf)]; dmode = GO('OPT_DIAG_TOP', 0) ~= 0;
% ---------------- front bay: FBHS (Size C, F.3.2.1.b) + posts ----------------
add(BB, F1, 'FBHS lower', 'support', 'F.3.2.1.b front bulkhead support (lower)', true);
add(BT, FUp, 'FBHS upper', 'support', 'F.3.2.1.b front bulkhead support (upper)', true);
if dmode
    add(BT, F1, 'FBHS diagonal', 'support', 'F.3.2.1.b front bulkhead support (diagonal)', true);
    pn = {'FUFAI post', 'rack post'}; pxs = [G('FUFAI_X'), G('RACK_LAT_X')];
    % 4 Nov 2026: the FLFAI tab foot (cad/exportFrameVariables) assumes a post at the pickup's own X - add it unless an
    % existing post is within 30 mm (macro add-on OPT_FLFAI_POST)
    if GO('OPT_FLFAI_POST', 1) ~= 0 && isfield(V, 'FLFAI_X') && all(abs(pxs - G('FLFAI_X')) > 30)
        pn{end + 1} = 'FLFAI post'; pxs(end + 1) = G('FLFAI_X');
    end
    % OPT_ACT_POST (5 Nov 2026, MR005-F): a post at the front rocker-pivot X (and at the damper-eye X when > 30 mm from
    % it) unless a post is within 30 mm - the rocker / damper laterals then end on a 3-D joint (post + FBHS + lateral)
    % instead of mid-rail. The bandsFirst front put the rocker at X -4 and the damper eye at X 14, 103 mm behind the
    % nearest FBHS joint: FBHS upper ran at 1.78, the damper lateral at 1.99 (no placeable mount brace).
    if GO('OPT_ACT_POST', 0) ~= 0 && isfield(V, 'FBCP_X')
        ax = G('FBCP_X'); if isfield(V, 'FDCP_X') && abs(G('FDCP_X') - ax) > 30, ax(end + 1) = G('FDCP_X'); end
        for q = 1:numel(ax)
            if all(abs(pxs - ax(q)) > 30), pn{end + 1} = sprintf('actuation post %d', q); pxs(end + 1) = ax(q); end %#ok<AGROW>
        end
    end
    for k = 1:numel(pxs)
        t = (pxs(k) - bx) / (fx - bx);
        % OPT_PEDAL_TRAY (MR004 pass 2): a floor lateral at the FLFAI / FUFAI post feet - the pedal tray - carries the
        % front-leg pickups' lateral loads (the pedal box sits on it)
        if GO('OPT_PEDAL_TRAY', 0) ~= 0 && any(strcmp(pn{k}, {'FUFAI post', 'FLFAI post'}))
            ft = lerp(BB, F1, t); lat(pxs(k), ft(2), ft(3), sprintf('pedal tray lateral %s', strtok(pn{k})), 'mount', 'pedal tray / front-leg lateral (F.3.3)', false);
        end
        % OPT_POST_TO_UPPER (MR004): posts run lower FBHS -> UPPER FBHS (crossing the diagonal), so a front-leg pickup
        % above the diagonal still sits on its post (MR004's FUFAI at Z 365 was 82 mm above the rev D post top)
        if GO('OPT_POST_TO_UPPER', 0) ~= 0, top = lerp(BT, FUp, t); else, top = lerp(BT, F1, t); end
        add(lerp(BB, F1, t), top, pn{k}, 'mount', 'pickup post (F.3.3 non-structural allowed)', false);
    end
else
    add(BB, F8, 'FBHS diagonal', 'support', 'F.3.2.1.b front bulkhead support (diagonal)', true);
end
add(BT, [fx fhby fhbz], 'FH brace', 'impact', 'F.3.2.1.d Front Hoop bracing', true);
if GO('OPT_STRUT', 1) ~= 0
    t = (G('STRUT_X') - fx) / (M8(1) - fx); add([fx fhby fhbz], lerp(F8, M8, t), 'FH strut', 'structural', 'F.3.2.1.o structural', false);
end
% ---------------- Side Impact Structure (Size B, F.3.2.1.e) ----------------
add(F1, M1, 'SIS lower', 'impact', 'F.3.2.1.e side impact (lower)', true);
add(F8, M8, 'SIS upper', 'impact', 'F.3.2.1.e side impact (upper)', true);
add(F1, M8, 'SIS diagonal', 'impact', 'F.3.2.1.e side impact (diagonal)', true);
% ---------------- Front Hoop laterals / floor ----------------
lat(fx, fy, fz0, 'FH base lateral', 'structural', 'F.3.2.1.o structural', false);
lat(fx, fy, f7, 'FH lower-pickup lateral', 'structural', 'F.3.2.1.o structural', false);
if GO('OPT_FH_UF', 1) ~= 0, lat(fx, fy, uf, 'FH USIS lateral', 'structural', 'F.3.2.1.o structural', false); end
if GO('OPT_FURAI_LAT', 0) ~= 0, lat(fx, fy, G('FURAI_Z'), 'FH upper-pickup lateral', 'mount', 'pickup lateral', false); end
add(F7, [fx 0 fz0], 'FH A-frame', 'structural', 'F.3.2.1.o structural', false);
x1 = G('FLOOR_X1'); x2 = G('FLOOR_X2');
lat(x1, yAt(x1, fx, fy, M1(1), mhy), sisz, 'floor lateral 1', 'structural', 'F.3.2.1.o structural (seat floor)', false);
lat(x2, yAt(x2, fx, fy, M1(1), mhy), sisz, 'floor lateral 2', 'impact', 'F.3.2.1.j harness attachment (anti-sub)', true);
add([fx fy sisz], [x2 -yAt(x2, fx, fy, M1(1), mhy) sisz], 'floor X-brace', 'structural', 'F.3.2.1.o structural', false);
% ---------------- rack / rocker / damper laterals ----------------
rx = G('RACK_LAT_X'); tr = (rx - bx) / (fx - bx);
if dmode, RK = lerp(BB, F1, tr); lat(rx, RK(2), G('RACK_LAT_Z'), 'rack lateral', 'mount', 'rack mount (F.3.3)', false);
else, RK = lerp(BB, F8, tr); lat(rx, RK(2), RK(3), 'rack lateral', 'mount', 'rack mount (F.3.3)', false); end
if G('OPT_FRONT_ROCKER_LAT') ~= 0
    dxx = G('FDCP_X'); rkx = G('FBCP_X');
    A1 = lerp(BT, FUp, (dxx - bx) / (fx - bx));
    if GO('OPT_FRONT_ROCKER_UP', 0) ~= 0, A2 = lerp(BT, FUp, (rkx - bx) / (fx - bx)); else, A2 = lerp(BB, F1, (rkx - bx) / (fx - bx)); end
    lat(dxx, A1(2), A1(3), 'damper lateral', 'mount', 'damper mount (F.3.3)', false);
    lat(rkx, A2(2), A2(3), 'rocker lateral', 'mount', 'rocker mount (F.3.3)', false);
end
% ---------------- Main Hoop laterals, harness bar, HR bars, rear ----------------
bz = G('MH_BRACE_Z');
lat(MHXf(sisz), mhy, sisz, 'MH base lateral', 'impact', 'F.3.2.1.j harness attachment (lap belts)', true);
lat(MHXf(G('RLFAI_Z')), mhy, G('RLFAI_Z'), 'MH lower-pickup lateral', 'structural', 'F.3.2.1.o structural', false);
lat(MHXf(G('ENG_LAT_F_Z')), mhy, G('ENG_LAT_F_Z'), 'front engine lateral', 'mount', 'engine mount (F.3.3)', false);
if GO('OPT_HR', 0) ~= 0
    for zh = [G('HR_Z1') G('HR_Z2')], lat(MHXf(zh), MHYf(zh), zh, sprintf('HR bar Z%.0f', zh), 'mount', 'head-restraint mount (T.2.8)', false); end
end
lat(MHXf(mzt), mhy, mzt, 'shoulder-harness bar', 'hoop', 'F.3.2.1.k shoulder harness mounting bar', true);
add([MHXf(bz) MHYf(bz) bz], PT, 'MH brace', 'impact', 'F.3.2.1.h Main Hoop bracing', true);
% OPT_REAR_BOX_FREE (4 Nov 2026, MR005-F): FS T 3.11.5 needs only a node-to-node triangulated support from the brace foot PT
% back to M1 and M8 (rules/frameViewTriangulation), so the four-member box is one solution, not the rule: its members become
% removable and a PT-M1 diagonal is offered; optimizeFrameMembers keeps whatever the side-view test and the loads need
rbFree = GO('OPT_REAR_BOX_FREE', 0) ~= 0;
add(PB, PT, 'rear post', 'support', 'F.3.2.1.i MH bracing support', ~rbFree);
add(M1, PB, 'rear lower rail', 'support', 'F.3.2.1.i MH bracing support', ~rbFree);
add(PT, M8, 'rear upper rail', 'support', 'F.3.2.1.i MH bracing support', ~rbFree);
add(M8, PB, 'rear diagonal', 'support', 'F.3.2.1.i MH bracing support (triangulation)', ~rbFree);
if rbFree, add(M1, PT, 'rear support diagonal', 'support', 'FS T 3.11.5 MH bracing support (PT to M1)', false); end
if isFS, add([MHXf(mzt) mhy mzt], PT, 'harness-bar strut', 'impact', 'FS T 3.2.1 restraint harness attachment (shoulder bar bracing, T 5.5)', true);
else, add([MHXf(mzt) mhy mzt], PT, 'harness-bar strut', 'support', 'F.3.2.1.l shoulder harness bar bracing', true); end
if GO('OPT_LPSTRUT', 1) ~= 0
    lx = G('LPSTRUT_X'); add([MHXf(G('RLFAI_Z')) mhy G('RLFAI_Z')], [lx yAt(lx, M1(1), mhy, px, py) sisz], 'rear lower-pickup strut', 'mount', 'pickup strut (F.3.3)', false);
end
tx = G('RTLI_X');
if dmode
    ty = yAt(tx, M1(1), mhy, px, py);
    if tx < M8(1)
        % CAD rev E (cad/MR004_build_car_E.bas): ahead of the Main Hoop upper-SIS node the post top lands on the Upper SIS
        add([tx ty sisz], lerp(F8, M8, (tx - F8(1)) / (M8(1) - F8(1))), 'toe-link post', 'mount', 'toe-link mount (F.3.3)', false);
    else
        tzd = M8(3) + (PB(3) - M8(3)) * ((tx - M8(1)) / (px - M8(1)));
        add([tx ty sisz], [tx yAt(tx, M8(1), mhy, px, py) tzd], 'toe-link post', 'mount', 'toe-link mount (F.3.3)', false);
    end
else
    add([G('RTLI_X') G('RTLI_Y') G('RTLI_Z')], [tx yAt(tx, M1(1), mhy, px, py) sisz], 'toe-link strut', 'mount', 'toe-link mount (F.3.3)', false);
end
lat(px, py, sisz, 'rear base lateral', 'structural', 'F.3.2.1.o structural', false);
lat(px, py, G('ENG_LAT_R_Z'), 'rear engine lateral', 'mount', 'engine mount (F.3.3)', false);
% OPT_REAR_ROCKER_LAT (5 Nov 2026, MR002F frameTabCheck): the rear rocker clevis plane (normal = rocker axis through RBCP)
% cut the rear post 66 mm from the pivot (window 17.1-23). A lateral between the rear posts at the Z where that plane
% cuts it at tab-window centre (20 mm + tube radius from the pivot); the higher root (above the diff and chain)
if GO('OPT_REAR_ROCKER_LAT', 1) ~= 0 && isfield(V, 'RBCP_X') && isfield(V, 'RBCAX_X')
    p = [G('RBCP_X') G('RBCP_Y') G('RBCP_Z')]; a = [G('RBCAX_X') G('RBCAX_Y') G('RBCAX_Z')]; a = a / norm(a);
    dR = GO('TUBE_OD', 25.4) / 2 + 20; dx = px - p(1);
    if abs(a(2)) > 1e-6 && abs(dx) < dR
        % dy(w) = -(a1 dx + a3 w) / a2;  dx^2 + dy^2 + w^2 = dR^2  ->  quadratic in w = z - p3
        cq = [1 + (a(3) / a(2))^2, 2 * a(1) * a(3) * dx / a(2)^2, dx^2 + (a(1) * dx / a(2))^2 - dR^2];
        w = roots(cq); w = real(w(abs(imag(w)) < 1e-9));
        if ~isempty(w), lat(px, py, p(3) + max(w), 'rear rocker lateral', 'mount', 'rear rocker mount (F.3.3)', false); end
    end
end
lat(px, py, pzt, 'rear top lateral', 'support', 'F.3.2.1.i MH bracing support (brace-end tie)', ~rbFree);
% ---------------- engine mount runs (outboard); the crankcase ties the four lugs ----------------
EA = [G('ENG_A_X') G('ENG_A_Y') G('ENG_A_Z')]; EB = [G('ENG_B_X') G('ENG_B_Y') G('ENG_B_Z')];
EC = [G('ENG_C_X') G('ENG_C_Y') G('ENG_C_Z')]; ED = [G('ENG_D_X') G('ENG_D_Y') G('ENG_D_Z')];
el = G('ENG_LAT_F_Z'); erz = G('ENG_LAT_R_Z');
one(EA, [MHXf(el) mhy el], 'engine mount A', 'mount', 'engine mount (F.3.3)', false);
one(EB, [MHXf(el) -mhy el], 'engine mount B', 'mount', 'engine mount (F.3.3)', false);
one(EC, [px G('ENG_C_TY') erz], 'engine mount C', 'mount', 'engine mount (F.3.3)', false);
one(ED, [px G('ENG_D_TY') erz], 'engine mount D', 'mount', 'engine mount (F.3.3)', false);
eng = {EA, EB; EA, EC; EA, ED; EB, EC; EB, ED; EC, ED};
for k = 1:size(eng, 1), one(eng{k, 1}, eng{k, 2}, 'engine block', 'engine', 'CBR600RR crankcase (rigid tie)', false); end
% the engine's own CG (4 Nov 2026 review): a node tied rigidly to the four lugs carries the engine mass where it is - a
% quarter per lug put the CG at the lugs' centroid, ~170 mm above the real one
if isfield(V, 'ENG_CG_X')
    EG = [G('ENG_CG_X') G('ENG_CG_Y') G('ENG_CG_Z')];
    for Lg = {EA, EB, EC, ED}, one(EG, Lg{1}, 'engine block', 'engine', 'CBR600RR crankcase (rigid tie to its CG)', false); end
end
% rear damper bridge (MR004, car/carMR004.m): a lateral between the engine-mount runs C / D at ENG_LAT_R_Z, at the rear
% damper eyes' X (RDB_X), behind the engine envelope - the rear damper eyes hang under it
if GO('OPT_REAR_DAMPER_BRIDGE', 0) ~= 0
    xb = G('RDB_X'); ecT = [px G('ENG_C_TY') erz]; edT = [px G('ENG_D_TY') erz];
    one(lerp(EC, ecT, (xb - EC(1)) / (ecT(1) - EC(1))), lerp(ED, edT, (xb - ED(1)) / (edT(1) - ED(1))), 'rear damper bridge', 'mount', 'rear damper mount (F.3.3)', false);
end
% OPT_MOUNT_STRUTS (5 Nov 2026, MR002F r65 rear): a rocker pivot / damper eye that has no frame tube inside its tab window
% (hole centre 17.1-23 mm from the tube surface, buildTolerance().tab) gets a strut between two existing tubes, placed so
% its axis passes the pickup at window centre (r + 20 mm): for a rocker where the strut crosses the clevis plane (the
% plane normal to the rocker axis through the pivot - the ears lie in it), for a two-force eye at closest approach.
% Shortest such strut wins (mass); it is mirrored. The rear rocker lateral above is tried first. (ms* names: this is the
% parent workspace of the nested add / one / lat helpers)
if GO('OPT_MOUNT_STRUTS', 1) ~= 0
    msR = GO('TUBE_OD', 25.4) / 2; msW = msR + [17.1 23]; msD = msR + 20; msG = linspace(0, 1, 41);
    % keep-outs the strut must clear by r + 15 mm (actuationKeepOut keepOutClearance): engine envelope, diff (chain odR 272)
    msK = zeros(0, 6); msC0 = msR + 15;
    if isfield(V, 'ENGBOX_X0'), msK(end + 1, :) = [G('ENGBOX_X0') G('ENGBOX_X1') -G('ENGBOX_Y') G('ENGBOX_Y') G('ENGBOX_Z0') G('ENGBOX_Z1')]; end
    if isfield(V, 'DIFF_X') && isfield(V, 'DIFF_HALF'), msK(end + 1, :) = [G('DIFF_X') + [-136 136], G('DIFF_Y') + [-1 1] * G('DIFF_HALF'), G('DIFF_Z') + [-136 136]]; end
    msK = msK + [-1 1 -1 1 -1 1] * msC0; msTs = linspace(0, 1, 25).';
    for msC = {'FBCP', 'FDCP', 'RBCP', 'RDCP'}
        msN = msC{1}; if ~isfield(V, [msN '_X']), continue, end
        msP = [G([msN '_X']) G([msN '_Y']) G([msN '_Z'])]; msAx = []; msX = [msN(1) 'BCAX'];
        % two-force eye: the link (eye -> its rocker end <F|R>BCPR) must not run through the strut - the tube sits behind the eye
        msO = []; if any(strcmp(msN, {'FDCP', 'RDCP'})) && isfield(V, [msN(1) 'BCPR_X']), msO = [G([msN(1) 'BCPR_X']) G([msN(1) 'BCPR_Y']) G([msN(1) 'BCPR_Z'])] - msP; msO = msO / norm(msO); end
        if any(strcmp(msN, {'FBCP', 'RBCP'})) && isfield(V, [msX '_X']), msAx = [G([msX '_X']) G([msX '_Y']) G([msX '_Z'])]; msAx = msAx / norm(msAx); end
        msA = reshape([seg.a], 3, [])'; msB = reshape([seg.b], 3, [])'; msT = ~strcmp({seg.role}, 'engine') & ~startsWith({seg.grp}, 'engine mount');   % engine runs come off with the engine: not hosts
        if hostDist(msP, msAx, msA(msT, :), msB(msT, :)) <= msW(2) + 0.05, continue, end   % a tube in the window (or inside it: frameTabCheck reports that)
        msS = sign(msP(2)); if msS == 0, msS = 1; end
        msNr = find(msT & (msS * msA(:, 2).' > -1 | msS * msB(:, 2).' > -1));
        msDn = arrayfun(@(k) pointSeg(msP, msA(k, :), msB(k, :)), msNr); msNr = msNr(msDn < 400);
        msBest = inf; msBa = []; msBb = [];
        for mi = 1:numel(msNr)
            for mj = mi + 1:numel(msNr)
                for msU = msG
                    msPa = msA(msNr(mi), :) + msU * (msB(msNr(mi), :) - msA(msNr(mi), :));
                    for msV = msG
                        msPb = msA(msNr(mj), :) + msV * (msB(msNr(mj), :) - msA(msNr(mj), :)); msL = norm(msPb - msPa);
                        if msL < 60, continue, end
                        msDd = strutDist(msP, msAx, msPa, msPb); if isnan(msDd), continue, end
                        if ~isempty(msO), [~, msF] = pointSeg(msP, msPa, msPb); if (msF - msP) * msO.' > 0, continue, end, end
                        if ~isempty(msK), msQ = msPa + msTs * (msPb - msPa); if any(any(msQ(:, 1) > msK(:, 1).' & msQ(:, 1) < msK(:, 2).' & msQ(:, 2) > msK(:, 3).' & msQ(:, 2) < msK(:, 4).' & msQ(:, 3) > msK(:, 5).' & msQ(:, 3) < msK(:, 6).')), continue, end, end
                        msCc = abs(msDd - msD) + 0.01 * msL;
                        if msCc < msBest, msBest = msCc; msBa = msPa; msBb = msPb; end
                    end
                end
            end
        end
        if ~isempty(msBa) && abs(strutDist(msP, msAx, msBa, msBb) - msD) < (msW(2) - msW(1)) / 2
            add(msBa, msBb, [msN ' mount strut'], 'mount', 'rocker / damper mount (F.3.3)', false);
        end
    end
end
% ---------------- load points ----------------
lp = struct();
pk = {'FLFAI', 'FUFAI', 'FLRAI', 'FURAI', 'RLFAI', 'RUFAI', 'RLRAI', 'RURAI', 'RTLI', 'TRI', 'FBCP', 'FDCP', 'RBCP', 'RDCP', ...
      'AFWU', 'AFWL', 'ARWU', 'ARWL'};   % aero pickups (MR005-F): front / rear wing upper + lower mounts
for k = 1:numel(pk), n = pk{k}; if isfield(V, [n '_X']), lp.(n) = [G([n '_X']) G([n '_Y']) G([n '_Z'])]; end, end
lp.ENG = {EA, EB, EC, ED};
if isfield(V, 'ENG_CG_X'), lp.ENG_CG = [G('ENG_CG_X') G('ENG_CG_Y') G('ENG_CG_Z')]; end
if isfield(V, 'DIFF_X'), lp.DIFF = [G('DIFF_X') G('DIFF_Y') G('DIFF_Z')]; end
FM = buildTopology(seg, lp, V);
FM.V = V;
FM.stations = struct('BT', BT, 'BB', BB, 'F1', F1, 'F8', F8, 'M1', M1, 'M8', M8, 'PB', PB, 'PT', PT, 'FUp', FUp);
end

% =====================================================================================================================
function FM = buildTopology(seg, lp, V)
tolMerge = 1.0; tolOn = 6.0;          % mm: endpoint merge; point-on-tube (macro rounding, e.g. the toe-link post top)
nS = numel(seg); A = reshape([seg.a], 3, [])'; B = reshape([seg.b], 3, [])';
X = uniquetolRows([A; B], tolMerge);
isTube = ~strcmp({seg.role}, 'engine');
% crossings between tubes (floor X-brace) -> nodes
for i = find(isTube)
    for j = find(isTube)
        if j <= i, continue, end
        [d, pm, ti, tj] = segSeg(A(i, :), B(i, :), A(j, :), B(j, :));
        if d < 2 && ti > 0.02 && ti < 0.98 && tj > 0.02 && tj < 0.98, X(end + 1, :) = pm; end %#ok<AGROW>
    end
end
% load points: project the hardpoint onto the nearest tube (its tab foot), add a node there
loadFoot = struct(); loadPoint = struct(); footRows = cell(0, 3);
fn = fieldnames(lp);
for k = 1:numel(fn)
    nm = fn{k};
    if strcmp(nm, 'ENG')
        L = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'};
        for q = 1:4, loadFoot.(L{q}) = lp.ENG{q}; loadPoint.(L{q}) = lp.ENG{q}; end
        continue
    end
    if strcmp(nm, 'ENG_CG'), loadFoot.ENG_CG = lp.ENG_CG; loadPoint.ENG_CG = lp.ENG_CG; continue, end
    if strcmp(nm, 'DIFF')
        p = lp.DIFF;
        if getOpt(V, 'OPT_DIFF_NODES', 0) ~= 0
            % MR004: the diff-carrier structure delivers the chain pull into the rear-post NODES (base lateral and rear
            % engine lateral) - the requirement the carrier plates are designed to (frameLoadCasesFE splits by height)
            for s2 = [1 -1]
                sf = '_L'; if s2 < 0, sf = '_R'; end
                loadFoot.(['DIFF' sf]) = [V.POST_X, s2 * V.POST_Y, V.SIS_LO_Z]; loadPoint.(['DIFF' sf]) = p;
                loadFoot.(['DIFFU' sf]) = [V.POST_X, s2 * V.POST_Y, V.ENG_LAT_R_Z]; loadPoint.(['DIFFU' sf]) = p;
            end
            continue
        end
        for s2 = [1 -1]   % MR003: diff carriers on both rear posts at the diff height
            f = [V.POST_X, s2 * V.POST_Y, p(3)]; X(end + 1, :) = f; %#ok<AGROW>
            if s2 > 0, n2 = 'DIFF_L'; else, n2 = 'DIFF_R'; end
            loadFoot.(n2) = f; loadPoint.(n2) = p;
        end
        continue
    end
    for sgn = [1 -1]
        q = lp.(nm) .* [1 sgn 1]; n2 = [nm '_L']; if sgn < 0, n2 = [nm '_R']; end
        best = inf; f = q;
        for i = find(isTube)
            [dd, ff] = pointSeg(q, A(i, :), B(i, :));
            if dd < best, best = dd; f = ff; end
        end
        % the CAD's own tab foot (cad/exportFrameVariables <hp>_TFX/Y/Z) wins (4 Nov 2026 review: a projection onto the
        % nearest tube put FUFAI on the FBHS upper, 66 mm from its CAD foot, when the post was missing) - snapped onto the
        % tube it lies on; a foot that is on no tube is reported (footCheck) and the projection is used
        % rockers (5 Nov 2026): the rocker body fixes the clevis plane, so the foot is where that plane cuts the nearest tube
        % axis (the perpendicular projection gave a foot the clevis never reaches)
        rax = [nm(1) 'BCAX'];
        if any(strcmp(nm, {'FBCP', 'RBCP'})) && isfield(V, [rax '_X'])
            u = [V.([rax '_X']), sgn * V.([rax '_Y']), V.([rax '_Z'])]; u = u / norm(u); bc = inf;
            for i = find(isTube)
                da = (A(i, :) - q) * u'; db = (B(i, :) - q) * u';
                if da * db <= 0 && abs(da - db) > 1e-9
                    c2 = A(i, :) + da / (da - db) * (B(i, :) - A(i, :));
                    if norm(c2 - q) < bc, bc = norm(c2 - q); f = c2; end
                end
            end
            X(end + 1, :) = f; loadFoot.(n2) = f; loadPoint.(n2) = q; %#ok<AGROW>
            continue
        end
        if isfield(V, [nm '_TFX'])
            tf = [V.([nm '_TFX']), sgn * V.([nm '_TFY']), V.([nm '_TFZ'])]; bt = inf; ft = tf;
            for i = find(isTube), [dd, ff] = pointSeg(tf, A(i, :), B(i, :)); if dd < bt, bt = dd; ft = ff; end, end
            footRows(end + 1, :) = {n2, bt, norm(ft - f)}; %#ok<AGROW>
            if bt <= tolOn, f = ft; end
        end
        X(end + 1, :) = f; loadFoot.(n2) = f; loadPoint.(n2) = q; %#ok<AGROW>
    end
end
X = uniquetolRows(X, 6);   % joints closer than 6 mm (a quarter tube diameter) are one joint: no stub elements
% split every tube at the nodes lying on it
grpNames = unique({seg.grp}, 'stable'); memberOf = zeros(nS, 1);
for i = 1:nS, memberOf(i) = find(strcmp(grpNames, seg(i).grp)); end
E = zeros(0, 2); elMember = zeros(0, 1);
for i = 1:nS
    a = A(i, :); b = B(i, :); L = norm(b - a); u = (b - a) / L;
    t = (X - a) * u'; d = vecnorm(X - a - t * u, 2, 2);
    if ~isTube(i), on = [nearestNode(X, a); nearestNode(X, b)];  % the engine tie only joins its lugs
    else
        on = find(d < tolOn & t > -tolMerge & t < L + tolMerge); [~, o] = sort(t(on)); on = on(o);
    end
    for k = 1:numel(on) - 1
        if on(k) ~= on(k + 1), E(end + 1, :) = [on(k) on(k + 1)]; elMember(end + 1, 1) = memberOf(i); end %#ok<AGROW>
    end
end
[~, iu] = unique(sort(E, 2), 'rows', 'stable'); E = E(iu, :); elMember = elMember(iu);
% floating tube ends (a macro line that stops short of the tube it was meant to reach - e.g. the toe-link post top when
% RTLI_X is ahead of the MH / USIS node): join the end to the nearest point of another member and REPORT it, the CAD must
% be fixed the same way
deg = accumarray(E(:), 1, [size(X, 1) 1]); snaps = cell(0, 3);
for nd = find(deg == 1)'
    e0 = find(any(E == nd, 2), 1); m0 = elMember(e0); best = inf; bp = []; be = 0;
    for e = 1:size(E, 1)
        if elMember(e) == m0 || strcmp(seg(find(memberOf == elMember(e), 1)).role, 'engine'), continue, end
        [dd, ff] = pointSeg(X(nd, :), X(E(e, 1), :), X(E(e, 2), :));
        if dd < best, best = dd; bp = ff; be = e; end
    end
    if best < 150
        X(end + 1, :) = bp; nn = size(X, 1); a = E(be, 1); b = E(be, 2); mm = elMember(be);   %#ok<AGROW>
        E(be, :) = [a nn]; E(end + 1, :) = [nn b]; elMember(end + 1, 1) = mm;               %#ok<AGROW>
        E(end + 1, :) = [nd nn]; elMember(end + 1, 1) = m0;                                 %#ok<AGROW>
        snaps(end + 1, :) = {grpNames{m0}, grpNames{mm}, best};                             %#ok<AGROW>
    end
end
FM.snaps = cell2table(snaps, 'VariableNames', {'member', 'joinedTo', 'gap_mm'});
FM.footCheck = cell2table(footRows, 'VariableNames', {'loadPoint', 'cadFootToTube_mm', 'cadFootToProjection_mm'});   % > 1 mm: the FE and the CAD disagree
% members table
nM = numel(grpNames); name = grpNames(:); role = cell(nM, 1); app = role; side = role; pair = role; mand = false(nM, 1); Lm = zeros(nM, 1);
for m = 1:nM
    i = find(memberOf == m, 1); role{m} = seg(i).role; app{m} = seg(i).app; mand(m) = seg(i).mand;
    e = elMember == m; Lm(m) = sum(vecnorm(X(E(e, 2), :) - X(E(e, 1), :), 2, 2));
    s = grpNames{m};
    if endsWith(s, '_L'), side{m} = 'L'; pair{m} = s(1:end - 2);
    elseif endsWith(s, '_R'), side{m} = 'R'; pair{m} = s(1:end - 2);
    else, side{m} = 'C'; pair{m} = s; end
end
cls = containers.Map({'hoop', 'impact', 'support', 'structural', 'mount', 'engine'}, {'A', 'B', 'C', 'C', 'NS', '-'});
ruleClass = cellfun(@(r) cls(r), role, 'UniformOutput', false);
removable = ~mand & ~strcmp(role, 'engine');
FM.members = table(name, role, app, ruleClass, pair, side, Lm, mand, removable, 'VariableNames', ...
    {'name', 'role', 'application', 'ruleClass', 'pair', 'side', 'length_mm', 'mandatory', 'removable'});
FM.X = X; FM.E = E; FM.elMember = elMember;
fn = fieldnames(loadFoot); loadNode = struct();
for k = 1:numel(fn), loadNode.(fn{k}) = nearestNode(X, loadFoot.(fn{k})); end
FM.loadNode = loadNode; FM.loadPoint = loadPoint; FM.loadFoot = loadFoot;
end

function j = nearestNode(X, p)
[~, j] = min(vecnorm(X - p, 2, 2));
end

function U = uniquetolRows(P, tol)
U = zeros(0, 3);
for i = 1:size(P, 1)
    if isempty(U) || min(vecnorm(U - P(i, :), 2, 2)) > tol, U(end + 1, :) = P(i, :); end %#ok<AGROW>
end
end

function [d, f] = pointSeg(p, a, b)
ab = b - a; t = min(max(((p - a) * ab') / (ab * ab'), 0), 1); f = a + t * ab; d = norm(p - f);
end

function [d, pm, s, t] = segSeg(p1, q1, p2, q2)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1'; e = d2 * d2'; f = d2 * r';
c = d1 * r'; b = d1 * d2'; den = a * e - b^2;
if den < 1e-9, d = inf; pm = p1; s = 0; t = 0; return, end
s = min(max((b * f - c * e) / den, 0), 1); t = min(max((b * s + f) / e, 0), 1); s = min(max((b * t - c) / a, 0), 1);
c1 = p1 + d1 * s; c2 = p2 + d2 * t; d = norm(c1 - c2); pm = (c1 + c2) / 2;
end

function V = toStruct(V)
if ischar(V) || isstring(V)
    txt = fileread(V); tok = regexp(txt, '"([^"]+)"\s*=\s*([-\d.eE+]+)', 'tokens');
    V = struct(); for k = 1:numel(tok), V.(tok{k}{1}) = str2double(tok{k}{2}); end
elseif iscell(V)
    S = struct(); for k = 1:size(V, 1), S.(V{k, 1}) = V{k, 2}; end; V = S;
end
end

function v = getOpt(V, n, d)
if isfield(V, n), v = V.(n); else, v = d; end
end


function d = hostDist(p, ax, A, B)
%HOSTDIST tab distance (axis) from pickup p to the nearest tube: rocker (ax given) = clevis-plane cut, else closest point
d = inf;
for i = 1:size(A, 1)
    di = strutDist(p, ax, A(i, :), B(i, :), 0); if ~isnan(di), d = min(d, di); end
end
end

function d = strutDist(p, ax, a, b, e)
%STRUTDIST axis distance from p to the segment a-b; with a rocker axis ax, the distance to where a-b crosses the plane
%through p normal to ax (NaN when it does not cross between e and 1-e of its length; e = 0.05 for a new strut - the
%gusseted ears need tube both sides - and 0 for an existing host)
if nargin < 5, e = 0.05; end
if isempty(ax)
    u = b - a; t = max(0, min(1, ((p - a) * u') / (u * u'))); d = norm(a + t * u - p);
    if t < e || t > 1 - e, d = NaN; end
    return
end
da = (a - p) * ax'; db = (b - p) * ax';
if da * db > 0 || abs(da - db) < 1e-9, d = NaN; return, end
t = da / (da - db); if t < e || t > 1 - e, d = NaN; return, end
d = norm(a + t * (b - a) - p);
end
