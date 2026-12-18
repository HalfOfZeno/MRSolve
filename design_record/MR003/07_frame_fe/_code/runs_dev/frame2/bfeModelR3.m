function M = bfeModelR3(S, hpF, hpR, opts)
%BFEMODELR3 MR003 frame r3 (17 Nov 2026, frame workstream; SHADOW in runs/_dev/frame, not yet in structure/bfe).
% Handoffs/MR003_member_logic_r2.md section 2 (lightest legal start set) + the frame export's D14-D21, built as DATA on
% any stations and corners, so it re-runs on the final pick and on every corner re-solve.
%   M = bfeModelR3(S, hpF, hpR, opts)
%     S         frameStations of the pick (Step 6 cache out.S)
%     hpF, hpR  corner hardpoints (Step 7 cache out.hp.front / out.hp.rear): .lower/.upper.legPoints [front leg; rear leg]
%     opts.brace     'PT' (user D8: MH brace -> rear-post top) | 'CT' (brace -> top of the cage front post, SSOT C2)
%     opts.family    '1.25' (SSOT C1: A* 1.25x0.083, B* 1.25x0.049, C 1x0.049, N 0.75x0.035) | '1' (A 1x0.095,
%                    B 1x0.065, C 1x0.049, N 0.75x0.035)
%     opts.frontBay  'A' (r2 pattern A: BT-PU-FUp upper FBHS, diagonals BT-PL, PL-FUp) | 'D19' (straight upper FBHS
%                    BT-F8, diagonal PL-F8, FUFAI post PL-PU + rail PU-F8 at N)
%     opts.pool      cellstr of pool members to add (r2 section 3): floorX, floorXbb, topX, bhDiag, PUx, PLx, F1x, M1x,
%                    PTx, CTx, rearDiag, cageTopX, cageBotX, cockpitFloorX
%     opts.angleMin  MH-brace angle to the hoop incl. the 0.5 deg build tolerance (default 30.5); CT is placed so that
%                    BOTH the side-view angle (MRSolve's rule row) and the 3-D included angle reach it
%     opts.plateT, opts.plateKnock   diff-carrier shear plate (1.0 mm steel; knock-down for the half-shaft slot, 1)
%     opts.tabMin    pickup centre to tube surface, mm (15); opts.bulkheadHalfY (184.1)
%   M.nodes, M.members (a, b, mirror, cls, tube, note), M.tubes, M.loads, M.views, M.hosts, M.plates, M.info
if nargin < 4 || isempty(opts), opts = struct(); end
brace = gf(opts, 'brace', 'PT'); fam = gf(opts, 'family', '1.25'); bay = gf(opts, 'frontBay', 'A');
in = 25.4;
switch fam
    case '1.25', tb = struct('A', [1.250 0.083] * in, 'B', [1.250 0.049] * in, 'C', [1.000 0.049] * in, 'N', [0.750 0.035] * in);
    case '1',    tb = struct('A', [1.000 0.095] * in, 'B', [1.000 0.065] * in, 'C', [1.000 0.049] * in, 'N', [0.750 0.035] * in);
    otherwise, error('bfeModelR3:family', 'family must be ''1.25'' or ''1''');
end
tb.PLT = [20 1];                                            % shear-plate equivalent diagonal (section set in bfeR3Solve)
rC = tb.C(1) / 2; so = rC + gf(opts, 'tabMin', 15);         % front posts: pickup -> post centreline (C / N posts)
base = S.fh.baseZ; uz = gf(opts, 'usisZ', S.usisZ); fx = S.fh.x; fy = S.fh.y; py = S.post.y; r2 = 2 * S.tubeR;
mhX = S.mhX; if ~isa(mhX, 'function_handle'), mhX = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean); end
yLeg = @(z) S.mh.y + (z > S.mh.zTaper) .* (min(z, S.mh.zBend) - S.mh.zTaper) * (S.mh.yBend - S.mh.y) / (S.mh.zBend - S.mh.zTaper);
inb = @(p) p - [0 so 0] * sign(p(2));
nd = struct(); info = struct();
% ---- front ----------------------------------------------------------------------------------------------------------
by = gf(opts, 'bulkheadHalfY', 184.1);
nd.BB = [S.bh.x by S.bh.z0]; nd.BT = [S.bh.x by S.bh.z1];
nd.F1 = [fx fy base]; nd.F8 = [fx fy uz]; nd.FUp = [fx fy 412]; nd.FB = [fx fy S.fh.braceZ]; nd.FT = [fx fy - S.fh.r S.fh.topZ];
FLF = hpF.lower.legPoints(1, :); FLR = hpF.lower.legPoints(2, :); FUF = hpF.upper.legPoints(1, :); FUR = hpF.upper.legPoints(2, :);
if abs(FLR(1) - fx) > r2 || abs(FUR(1) - fx) > r2
    error('bfeModelR3:front', ['front rear-leg pickups are not on the front hoop (FLRAI X %.1f, FURAI X %.1f, FH X %.1f): ' ...
        'this front corner does not belong to these stations'], FLR(1), FUR(1), fx);
end
hostFLR = 'F1'; if abs(FLR(3) - base) > r2, nd.F7 = [fx fy FLR(3)]; hostFLR = 'F7'; end
hostFUR = 'F8'; if abs(FUR(3) - uz) > r2, nd.F9 = [fx fy FUR(3)]; hostFUR = 'F9'; end
nd.PL = inb(FLF); nd.PU = inb(FUF);
% ---- main hoop (the leg tapers above zTaper toward yBend) --------------------------------------------------------------
zH = S.harness(2);
nd.M1 = [mhX(base) S.mh.y base]; nd.M8 = [mhX(uz) yLeg(uz) uz];
nd.M3 = [mhX(zH) yLeg(zH) zH];
if abs(zH - S.mh.zTaper) > 2, nd.MK = [mhX(S.mh.zTaper) S.mh.y S.mh.zTaper]; end     % taper kink node
nd.MB = [mhX(S.mh.braceZ) yLeg(S.mh.braceZ) S.mh.braceZ];
nd.MT = [S.mh.topSurf(1) 150 S.mh.topSurf(2) - S.tubeR];
xf = [800 960];
for k = 1:2
    s = (xf(k) - nd.F1(1)) / (nd.M1(1) - nd.F1(1)); nd.(sprintf('FL%d', k)) = nd.F1 + s * (nd.M1 - nd.F1);
end
% ---- rear cage: pickups snapped to the side plane Y = post.y -------------------------------------------------------------
RLF = hpR.lower.legPoints(1, :); RLR = hpR.lower.legPoints(2, :); RUF = hpR.upper.legPoints(1, :); RUR = hpR.upper.legPoints(2, :);
nd.CL = [RLF(1) py RLF(3)]; nd.CU = [RUF(1) py RUF(3)]; nd.PB = [RLR(1) py RLR(3)]; nd.PM = [RUR(1) py RUR(3)];
nd.PT = [S.post.x py S.post.zTop];
info.rearTab = [abs(RLF(2)) abs(RUF(2)) abs(RLR(2)) abs(RUR(2))] - py - rC;       % pickup to rail SURFACE, mm
amin = gf(opts, 'angleMin', 30.5);
MB = nd.MB; legDown = unit([mhX(S.mh.zTaper) S.mh.y S.mh.zTaper] - MB);         % hoop leg below the brace node
if strcmp(brace, 'CT')
    xC = nd.CU(1);
    zSide = MB(3) - (xC - MB(1)) / tand(amin);                                   % side view (MRSolve rule row)
    ang3 = @(z) acosd(dot(unit([xC py z] - MB), legDown));
    lo = nd.CU(3) + 50; hi = MB(3) - 1;
    if ang3(hi) < amin, error('bfeModelR3:CT', 'no CT height reaches %.1f deg', amin); end
    for it = 1:60, zm = (lo + hi) / 2; if ang3(zm) >= amin, hi = zm; else, lo = zm; end, end
    z3 = hi; zCT = max(zSide, z3);
    nd.CT = [xC py zCT]; foot = 'CT';
    info.CT = struct('zSideView', zSide, 'z3D', z3, 'z', zCT, 'angleSide', atand((xC - MB(1)) / (MB(3) - zCT)), 'angle3D', ang3(zCT));
else
    foot = 'PT';
end
fv = nd.(foot) - MB; info.braceAngleSide = atand(fv(1) / -fv(3)); info.braceAngle3D = acosd(dot(unit(fv), legDown));
info.braceLength = norm(fv);
% ---- members (left side, mirrored unless 'n') ---------------------------------------------------------------------------
m = cell(0, 6);
fhChain = {'F1'}; if isfield(nd, 'F7'), fhChain{end+1} = 'F7'; end
fhChain{end+1} = 'F8';
if isfield(nd, 'F9') && nd.F9(3) < nd.FUp(3), fhChain{end+1} = 'F9'; end
if strcmp(bay, 'A'), fhChain{end+1} = 'FUp'; end                  % D19 has no upper-FBHS node on the FH
if isfield(nd, 'F9') && nd.F9(3) >= nd.FUp(3), fhChain{end+1} = 'F9'; end
fhChain = [fhChain, {'FB', 'FT'}];
for k = 1:numel(fhChain) - 1, m(end+1, :) = {fhChain{k}, fhChain{k+1}, 'y', 'hoop', 'A', 'front hoop (T 3.10.1)'}; end %#ok<AGROW>
m(end+1, :) = {'FT', 'FT_', 'n', 'hoop', 'A', 'front hoop top'};
mid = {'M3'}; if isfield(nd, 'MK'), if nd.MK(3) < nd.M3(3), mid = {'MK', 'M3'}; else, mid = {'M3', 'MK'}; end, end
mhChain = [{'M1', 'M8'}, mid, {'MB', 'MT'}];
for k = 1:numel(mhChain) - 1, m(end+1, :) = {mhChain{k}, mhChain{k+1}, 'y', 'hoop', 'A', 'main hoop (T 3.9.1, one piece)'}; end %#ok<AGROW>
m = [m; {'MT', 'MT_', 'n', 'hoop', 'A', 'main hoop top'; 'M3', 'M3_', 'n', 'hoop', 'A', 'shoulder-harness bar (T 5.5)';
    'BB', 'BT', 'y', 'bulkhead', 'B', 'T 3.13'; 'BB', 'BB_', 'n', 'bulkhead', 'B', ''; 'BT', 'BT_', 'n', 'bulkhead', 'B', '';
    'BT', 'FB', 'y', 'bracing', 'B', 'FH bracing (T 3.12.1-2)';
    'F8', 'M8', 'y', 'impact', 'B', 'upper SIS (T 3.15.1)';
    'F1', 'FL1', 'y', 'impact', 'B', 'lower SIS (one member F1 -> M1)'; 'FL1', 'FL2', 'y', 'impact', 'B', ''; 'FL2', 'M1', 'y', 'impact', 'B', '';
    'F8', 'M1', 'y', 'impact', 'B', 'SIS diagonal (r2 #5)';
    'BB', 'PL', 'y', 'FBHS', 'C', 'lower FBHS (T 3.14.1)'; 'PL', 'F1', 'y', 'FBHS', 'C', ''}];
switch bay
    case 'A'
        % T 3.2.6: the upper FBHS BT-PU-FUp is a bent / multi-piece primary member when FUFAI sits off the BT-FUp line;
        % it must be supported at the maximum deviation by a primary-size member to a node: the post PL-PU then goes N -> C
        % (frame export D21). opts.postClass 'auto' (default) | 'N' | 'C'
        dev = norm(cross(nd.FUp - nd.BT, nd.PU - nd.BT)) / norm(nd.FUp - nd.BT); info.upperFBHSdeviation = dev;
        pc = gf(opts, 'postClass', 'auto'); if strcmp(pc, 'auto'), if dev > 25, pc = 'C'; else, pc = 'N'; end, end
        pcl = 'non-primary'; if strcmp(pc, 'C'), pcl = 'FBHS'; end
        m = [m; {'BT', 'PU', 'y', 'FBHS', 'C', 'upper FBHS'; 'PU', 'FUp', 'y', 'FBHS', 'C', '';
                 'BT', 'PL', 'y', 'FBHS', 'C', 'FBHS diagonal, bay 1'; 'PL', 'FUp', 'y', 'FBHS', 'C', 'FBHS diagonal, bay 2';
                 'PL', 'PU', 'y', pcl, pc, sprintf('front pickup post (r2 #11; upper FBHS kink %.0f mm)', dev)}];
    case 'D19'
        m = [m; {'BT', 'F8', 'y', 'FBHS', 'C', 'upper FBHS, straight to the USIS node (D19)';
                 'BT', 'PL', 'y', 'FBHS', 'C', 'FBHS diagonal, bay 1'; 'PL', 'F8', 'y', 'FBHS', 'C', 'FBHS diagonal, bay 2 (D19)';
                 'PL', 'PU', 'y', 'non-primary', 'N', 'FUFAI post'; 'PU', 'F8', 'y', 'non-primary', 'N', 'FUFAI rail (D19)'}];
        if strcmp(hostFLR, 'F7'), m(end+1, :) = {'PL', 'F7', 'y', 'non-primary', 'N', 'FLRAI node tie (D19)'}; end
    otherwise
        error('bfeModelR3:bay', 'frontBay must be ''A'' or ''D19''');
end
m = [m; {'MB', foot, 'y', 'bracing', 'B', 'MH brace (T 3.11.1-4)';
    foot, 'M8', 'y', 'bracing-support', 'C', 'rear rule core (T 3.11.5)'; 'M8', 'CU', 'y', 'bracing-support', 'C', 'rear rule core';
    'M1', 'CL', 'y', 'bracing-support', 'C', 'rear rule core (below the exhaust window)'; 'CL', 'CU', 'y', 'bracing-support', 'C', 'cage front post';
    'M1', 'CU', 'y', 'bracing-support', 'C', 'rear rule core (above the exhaust window)'}];
if strcmp(foot, 'PT')
    m(end+1, :) = {'PT', 'CU', 'y', 'bracing-support', 'C', 'rear rule core'};
else
    m(end+1, :) = {'CT', 'CU', 'y', 'bracing-support', 'C', 'cage front post, upper (brace-foot support)'};
end
m = [m; {'CU', 'PM', 'y', 'non-primary', 'N', 'upper cage rail'; 'CL', 'PB', 'y', 'non-primary', 'N', 'lower cage rail';
    'PB', 'PM', 'y', 'non-primary', 'N', 'rear post'}];
% ---- diff laterals and carriers (17 Nov: diff = team CAD DVT-DIFF-A-1; bearing housings at Y +64..+99 and -146..-116).
% The laterals across the rear post must clear the driven sprocket (OD S.chain.odR about the diff axis, on the chain line)
% by 15 + 2 mm: at the post X the sprocket spans Z = zc +- h, h = sqrt(R^2 - (X - xc)^2). A lateral at the RLRAI / RURAI
% height inside that band would cut the sprocket, so the low lateral drops to a post node PB0 under it and the high one
% rises to PH over it. Carrier plates (stand-in: C posts) join the two laterals at the bearing-housing Y.
Rs = S.chain.odR / 2 + 8; xs = S.diff.x; zs = S.diff.z; rL = tb.N(1) / 2; dxs = nd.PB(1) - xs;   % + 8: chain allowance
Rc = Rs + rL + 17;                                          % lateral centreline radius from the sprocket axis (15 + 2 mm)
cy = gf(opts, 'carrierY', [64 -116]);   % bearing-housing INBOARD faces (clear of the sprocket carrier at +104 and the flange at -166)
% frame2 (17 Nov): R04C's post pickups do not share an X (user: RURAI / RLRAI need not), so each lateral clears the
% sprocket band at ITS OWN post-node X (PB0 under it at the RLRAI X, PH over it at the RURAI X)
dxH = nd.PM(1) - xs; zLo = nd.PB(3); zHi = nd.PM(3);
if abs(dxs) < Rc, zLo = zs - sqrt(Rc^2 - dxs^2); end
if abs(dxH) < Rc, zHi = zs + sqrt(Rc^2 - dxH^2); end
info.sprocketBand = [zLo zHi];
lo = 'PB'; if zLo < nd.PB(3) - 1, nd.PB0 = [nd.PB(1) py zLo]; lo = 'PB0'; m(end+1, :) = {'PB0', 'PB', 'y', 'non-primary', 'N', 'rear post, below RLRAI (diff low lateral under the sprocket)'}; end
hiN = 'PM'; if zHi > nd.PM(3) + 1, nd.PH = [nd.PM(1) py min(zHi, nd.PT(3) - 30)]; hiN = 'PH'; m(end+1, :) = {'PM', 'PH', 'y', 'non-primary', 'N', 'rear post, above RURAI (diff high lateral over the sprocket)'}; m(end+1, :) = {'PH', 'PT', 'y', 'non-primary', 'N', 'rear post (wing pylons)'};
else, m(end+1, :) = {'PM', 'PT', 'y', 'non-primary', 'N', 'rear post (wing pylons)'}; end
latMode = gf(opts, 'diffLat', 'a');                          % 'a' laterals outside the sprocket disc | 'b' right of the sprocket plane only
if strcmp(latMode, 'b')
    lo = 'PB'; hiN = 'PM'; m = m(~(strcmp(m(:, 1), 'PB0') | strcmp(m(:, 2), 'PH') | strcmp(m(:, 1), 'PH') | (strcmp(m(:, 1), 'PM') & strcmp(m(:, 2), 'PT'))), :);
    nd = rmfieldIf(nd, {'PB0', 'PH'}); m(end+1, :) = {'PM', 'PT', 'y', 'non-primary', 'N', 'rear post (wing pylons)'};
    nd.DLa = [nd.PB(1) cy(1) nd.PB(3)]; nd.DLb = [nd.PB(1) cy(2) nd.PB(3)]; nd.DHa = [nd.PM(1) cy(1) nd.PM(3)]; nd.DHb = [nd.PM(1) cy(2) nd.PM(3)];
    m = [m; {'DLa', 'DLb', 'n', 'non-primary', 'N', 'diff low lateral (right of the sprocket plane only)'; 'DLb', 'PB_', 'n', 'non-primary', 'N', '';
             'DHa', 'DHb', 'n', 'non-primary', 'N', 'diff high lateral (right of the sprocket plane only)'; 'DHb', 'PM_', 'n', 'non-primary', 'N', '';
             'DLa', 'DHa', 'n', 'carrier', 'C', 'diff carrier, left bearing housing (plate stand-in)';
             'DLb', 'DHb', 'n', 'carrier', 'C', 'diff carrier, right bearing housing (plate stand-in)'}];
    info.diffLaterals = {'PB_ (right only)', 'PM_ (right only)'};
elseif strcmp(latMode, 'c')
    % frame2 (17 Nov 2026, strength screen): the laterals attach AT the post pickup nodes PB / PM (the PB0 / PH stubs carried
    % ~3 kN in shear over 44-66 mm) and slope to the carrier nodes, passing the chain plane outside the sprocket band:
    % below zLo at the RLRAI X, above zHi at the RURAI X.
    m = m(~(strcmp(m(:, 1), 'PB0') | strcmp(m(:, 2), 'PH') | strcmp(m(:, 1), 'PH') | (strcmp(m(:, 1), 'PM') & strcmp(m(:, 2), 'PT'))), :);
    nd = rmfieldIf(nd, {'PB0', 'PH'}); m(end+1, :) = {'PM', 'PT', 'y', 'non-primary', 'N', 'rear post (wing pylons)'};
    yc = S.engine.spr(2); tq = (yc - cy(1)) / (py - cy(1));
    zDL = min((zLo - nd.PB(3) * tq) / (1 - tq), nd.PB(3)); zDH = max((zHi - nd.PM(3) * tq) / (1 - tq), nd.PM(3));
    nd.DLa = [nd.PB(1) cy(1) zDL]; nd.DLb = [nd.PB(1) cy(2) zDL]; nd.DHa = [nd.PM(1) cy(1) zDH]; nd.DHb = [nd.PM(1) cy(2) zDH];
    m = [m; {'PB', 'DLa', 'n', 'non-primary', 'N', 'diff low lateral, from RLRAI under the sprocket'; 'DLa', 'DLb', 'n', 'non-primary', 'N', ''; 'DLb', 'PB_', 'n', 'non-primary', 'N', '';
             'PM', 'DHa', 'n', 'non-primary', 'N', 'diff high lateral, from RURAI over the sprocket'; 'DHa', 'DHb', 'n', 'non-primary', 'N', ''; 'DHb', 'PM_', 'n', 'non-primary', 'N', '';
             'DLa', 'DHa', 'n', 'carrier', 'C', 'diff carrier, left'; 'DLb', 'DHb', 'n', 'carrier', 'C', 'diff carrier, right'}];
    info.diffLaterals = {'PB', 'PM'}; info.diffLatZ = [zDL zDH];
elseif gf(opts, 'carriers', true)
    nd.DLa = [nd.(lo)(1) cy(1) nd.(lo)(3)]; nd.DLb = [nd.(lo)(1) cy(2) nd.(lo)(3)];
    nd.DHa = [nd.(hiN)(1) cy(1) nd.(hiN)(3)]; nd.DHb = [nd.(hiN)(1) cy(2) nd.(hiN)(3)];
    m = [m; {lo, 'DLa', 'n', 'non-primary', 'N', 'diff low lateral'; 'DLa', 'DLb', 'n', 'non-primary', 'N', ''; 'DLb', [lo '_'], 'n', 'non-primary', 'N', '';
             hiN, 'DHa', 'n', 'non-primary', 'N', 'diff high lateral'; 'DHa', 'DHb', 'n', 'non-primary', 'N', ''; 'DHb', [hiN '_'], 'n', 'non-primary', 'N', '';
             'DLa', 'DHa', 'n', 'carrier', 'C', 'diff carrier, left bearing housing (plate stand-in)';
             'DLb', 'DHb', 'n', 'carrier', 'C', 'diff carrier, right bearing housing (plate stand-in)'}];
else
    m = [m; {lo, [lo '_'], 'n', 'non-primary', 'N', 'diff low lateral'; hiN, [hiN '_'], 'n', 'non-primary', 'N', 'diff high lateral'}];
end
if ~any(strcmp(latMode, {'b', 'c'})), info.diffLaterals = {lo, hiN}; end
if gf(opts, 'sidePlates', false)
    m(end+1, :) = {'CL', 'PM', 'y', 'plate', 'PLT', 'side-bay shear plate CL-CU-PM-PB (equivalent diagonal, r2 #9; half-shaft slot)'};
end
% ---- centre nodes for the pool X members --------------------------------------------------------------------------------
nd.PX = xc(nd.PL, mir(nd.F1)); nd.BF = xc(nd.BB, mir(nd.F1)); nd.BX = xc(nd.BT, mir(nd.PU)); nd.FX = xc(nd.F1, mir(nd.FL2));
centre = {'PX', 'BF', 'BX', 'FX', 'DLa', 'DLb', 'DHa', 'DHb'};
pool = gf(opts, 'pool', {});
P = poolDefs(foot);
% cockpit-side X (17 Nov, frame workstream; not in the r2 pool): a second SIS diagonal F1-M8 crossing F8-M1 at a node SX
ixs = find(ismember(pool, {'sisX', 'sisXN'}), 1);
if ~isempty(ixs)
    [pa, pb] = closest(nd.F8, nd.M1, nd.F1, nd.M8); nd.SX = (pa + pb) / 2;
    cx = 'C'; if strcmp(pool{ixs}, 'sisXN'), cx = 'N'; end
    j = strcmp(m(:, 1), 'F8') & strcmp(m(:, 2), 'M1'); m(j, :) = [];
    m = [m; {'F8', 'SX', 'y', 'impact', 'B', 'SIS diagonal (r2 #5), to the X node'; 'SX', 'M1', 'y', 'impact', 'B', '';
             'F1', 'SX', 'y', 'stiffness', cx, 'second SIS diagonal (cockpit X, pool)'; 'SX', 'M8', 'y', 'stiffness', cx, ''}];
end
% upsizes (strength / stiffness moves within the four sizes)
ups = struct('cageC', {{'CU', 'PM'; 'CL', 'PB'}}, 'postC', {{'PB', 'PM'; 'PM', 'PT'; 'PB0', 'PB'; 'PM', 'PH'; 'PH', 'PT'}}, ...
    'diffLatC', {{'PB', 'DLa'; 'DLa', 'DLb'; 'DLb', 'PB_'; 'PB0', 'DLa'; 'DLb', 'PB0_'; 'PM', 'DHa'; 'DHa', 'DHb'; 'DHb', 'PM_'; 'PH', 'DHa'; 'DHb', 'PH_'}});
for k = 1:numel(pool)
    if any(strcmp(pool{k}, {'sisX', 'sisXN', 'plate2'})), continue, end
    if isfield(ups, pool{k})
        u = ups.(pool{k});
        for j = 1:size(u, 1), q = strcmp(m(:, 1), u{j, 1}) & strcmp(m(:, 2), u{j, 2}); m(q, 5) = {'C'}; end
        continue
    end
    if ~isfield(P, pool{k}), error('bfeModelR3:pool', 'unknown pool member %s', pool{k}); end
    m = [m; P.(pool{k})]; %#ok<AGROW>
end
% ---- extra nodes / members (engine-boss hosting studies, host-node trials) --------------------------------------------
xn = gf(opts, 'extraNodes', struct()); f = fieldnames(xn);
for k = 1:numel(f), nd.(f{k}) = xn.(f{k}); end
centre = [centre, gf(opts, 'extraCentre', {})];
xm = gf(opts, 'extraMembers', cell(0, 6)); if ~isempty(xm), m = [m; xm]; end
% ---- assemble ---------------------------------------------------------------------------------------------------------
used = unique(regexprep([m(:, 1); m(:, 2)], '_$', ''));
nm = fieldnames(nd); nm = nm(ismember(nm, used)); x = zeros(numel(nm), 3); for k = 1:numel(nm), x(k, :) = nd.(nm{k}); end
M.nodes = table(nm, x(:, 1), x(:, 2), x(:, 3), ismember(nm, centre), 'VariableNames', {'name', 'x', 'y', 'z', 'centre'});
M.members = cell2table(m, 'VariableNames', {'a', 'b', 'mirror', 'cls', 'tube', 'note'});
M.tubes = tb; M.topology = sprintf('r3 (%s brace, %s family, bay %s)', foot, fam, bay);
M.loads.front = {'PL', 'PU', hostFLR, hostFUR}; M.loads.rear = {'CL', 'CU', 'PB', 'PM'};
fb = {'BB', 'BT', 'PL', 'PU', 'F1', 'F8'}; if strcmp(bay, 'A'), fb{end+1} = 'FUp'; end; if isfield(nd, 'F7'), fb{end+1} = 'F7'; end
M.views.FBHS = fb;
M.views.SIS = {'F1', 'F8', 'M1', 'M8', 'FL1', 'FL2'}; if isfield(nd, 'F7'), M.views.SIS{end+1} = 'F7'; end; if isfield(nd, 'F9') && nd.F9(3) < nd.F8(3), M.views.SIS{end+1} = 'F9'; end   % frame2: hoop nodes between F1 and F8 if isfield(nd, 'SX') && any(strcmp(used, 'SX')), M.views.SIS{end+1} = 'SX'; end
M.views.MHBS = {'M1', 'M8', 'M3', 'MB', 'CL', 'CU', foot}; if isfield(nd, 'MK'), M.views.MHBS{end+1} = 'MK'; end
pt = gf(opts, 'plateT', 1.0); if any(strcmp(pool, 'plate2')), pt = 2.0; end   % side-bay plates only (opts.sidePlates)
M.plates = struct('member', 'CL-PM', 't', pt, 'knock', gf(opts, 'plateKnock', 1));
M.plates.bay = {'CL', 'CU', 'PM', 'PB'};
M.hosts = struct('FLFAI', 'PL', 'FUFAI', 'PU', 'FLRAI', hostFLR, 'FURAI', hostFUR, 'RLFAI', 'CL', 'RUFAI', 'CU', 'RLRAI', 'PB', 'RURAI', 'PM');
M.pick = struct('FLFAI', FLF, 'FUFAI', FUF, 'FLRAI', FLR, 'FURAI', FUR, 'RLFAI', RLF, 'RUFAI', RUF, 'RLRAI', RLR, 'RURAI', RUR);
M.info = info; M.foot = foot; M.family = fam; M.bay = bay; M.allNodes = nd; M.centreNames = centre;
end

function P = poolDefs(foot)
P.floorX = {'PL', 'PX', 'y', 'stiffness', 'N', 'front floor X through FLFAI (pool)'; 'PX', 'F1_', 'y', 'stiffness', 'N', ''};
P.floorXbb = {'BB', 'BF', 'y', 'stiffness', 'N', 'front floor X from the bulkhead corner (pool)'; 'BF', 'F1_', 'y', 'stiffness', 'N', ''};
P.topX = {'BT', 'BX', 'y', 'stiffness', 'N', 'top X, bulkhead bay, landing on FUFAI (pool)'; 'BX', 'PU_', 'y', 'stiffness', 'N', ''};
P.bhDiag = {'BB', 'BT_', 'n', 'stiffness', 'C', 'bulkhead diagonal (pool)'};
P.PUx = {'PU', 'PU_', 'n', 'strength', 'N', 'FUFAI lateral (pool)'};
P.PLx = {'PL', 'PL_', 'n', 'strength', 'N', 'FLFAI lateral (pool)'};
P.F1x = {'F1', 'F1_', 'n', 'strength', 'N', 'FH base lateral (pool)'};
P.M1x = {'M1', 'M1_', 'n', 'strength', 'N', 'MH base lateral (pool)'};
P.PTx = {'PT', 'PT_', 'n', 'strength', 'N', 'rear-post top lateral (pool)'};
P.CTx = {'CT', 'CT_', 'n', 'strength', 'N', 'cage front-post top lateral (pool)'};
P.rearDiag = {'PB', 'PT_', 'n', 'stiffness', 'N', 'rear-view diagonal (pool)'};
P.cageTopX = {'CU', 'PM_', 'n', 'stiffness', 'N', 'cage top plan diagonal (pool)'};
P.cageBotX = {'CL', 'PB_', 'n', 'stiffness', 'N', 'cage bottom plan diagonal (pool)'};
P.cockpitFloorX = {'F1', 'FX', 'y', 'stiffness', 'N', 'cockpit floor X (pool, last resort)'; 'FX', 'FL2_', 'y', 'stiffness', 'N', ''};
P.floorXC = P.floorX; P.floorXC(:, 5) = {'C'};
P.topXC = P.topX; P.topXC(:, 5) = {'C'};
P.cockpitFloorXC = P.cockpitFloorX; P.cockpitFloorXC(:, 5) = {'C'};
if ~strcmp(foot, 'CT'), P = rmfield(P, 'CTx'); end
end

function [pa, pb] = closest(p1, q1, p2, q2)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1'; e = d2 * d2'; f = d2 * r'; c = d1 * r'; b = d1 * d2';
den = a * e - b * b; s = min(max((b * f - c * e) / den, 0), 1); t = min(max((b * s + f) / e, 0), 1);
pa = p1 + s * d1; pb = p2 + t * d2;
end
function s = rmfieldIf(s, f), for k = 1:numel(f), if isfield(s, f{k}), s = rmfield(s, f{k}); end, end, end
function p = mir(p), p(2) = -p(2); end
function c = xc(a, b), s = a(2) / (a(2) - b(2)); c = a + s * (b - a); c(2) = 0; end
function u = unit(v), u = v / norm(v); end
function v = gf(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end

