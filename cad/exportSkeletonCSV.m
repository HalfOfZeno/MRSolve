function out = exportSkeletonCSV(varFile, csvFile, opts)
%EXPORTSKELETONCSV SimSuite -> SolidWorks skeleton export for the MR005 macro chain (4 Nov 2026).
%
%   out = exportSkeletonCSV(varFile)                 writes <car>_skeleton.csv beside varFile
%   out = exportSkeletonCSV(varFile, csvFile, opts)  opts.gussetLeg (mm) / opts.maxGussets
%
% One tagged CSV drives cad/MR005_1_Skeleton.bas -> MR005_2_Weldment.bas -> MR005_3_TabsGussets.bas.
% Every row is self-describing (first field = record type), so the macros never depend on column order
% between record types:
%   META,key,value
%   PARAM,NAME,value,source
%   POINT,NAME,GROUP,x,y,z,note          GROUP: WHEEL PICKUP OUTBOARD ACTUATION MOUNT STATION NODE DRIVER
%   LINK,NAME,POINT_A,POINT_B,GROUP      suspension / actuation centrelines (reference geometry)
%   MEMBER,NAME,NODE_A,NODE_B,ROLE,CLASS,OD,WALL,MANDATORY,U_STATIC,U_BUCKLING,APPLICATION
%   HOOP,NAME,ROLE,CLASS,OD,WALL,POLYGON,U_STATIC,U_BUCKLING,APPLICATION
%          POLYGON = NODE:R;NODE:R;...  control polygon, R = centreline bend radius at that corner (0 = sharp)
%   TAB,PICKUP,FOOT_NODE,AX,AY,AZ,KIND,LINK_TO,LOAD_N
%          AX..AZ = bolt axis (blank: the macro uses link x host-tube, see MR005_3), KIND RODEND|ROCKER|DAMPER
%   GUSSET,NODE,MEMBER_A,MEMBER_B,LEG_MM,T_MM
%
% Frame: origin front-axle centre on the ground, X rearward, Y left, Z up, mm (SolidWorks X/Y/Z = car X/Y/Z, the
% MR002E-MR005 CAD convention). BOTH SIDES are written explicitly (_L / _R): the macros never mirror, so what is in
% this file is exactly what the CAD gets.
%
% Topology: the members are frameMacroModel's (the same tubes the FE sized); sizes and utilisations come from
% <car>_tube_schedule.csv. When the pickup-first ground structure (MR005 handoff 5.3) lands, it writes the same
% MEMBER rows - only the topology changes, the macros do not.
% Teaching note: a CAD exchange format should carry topology (who connects to whom) and not just coordinates. A
% list of points forces the CAD side to re-derive the frame, and then the frame that is built is not the frame that
% was analysed.
if nargin < 3 || isempty(opts), opts = struct(); end
[rep, base] = fileparts(varFile); car = strtok(base, '_');
if nargin < 2 || isempty(csvFile), csvFile = fullfile(rep, [car '_skeleton.csv']); end
V = readVars(varFile);
FM = frameMacroModel(V);
S = table(); f = fullfile(rep, [car '_tube_schedule.csv']); if isfile(f), S = readtable(f, 'TextType', 'string'); end
H = table(); f = fullfile(rep, [car '_FEA_hotspots.csv']); if isfile(f), H = readtable(f, 'TextType', 'string'); end
gLeg = getfield_or(opts, 'gussetLeg', 80);          % EN 1993-1-9 Table 8.4 detail 1: 50 < L <= 80 mm keeps FAT 71
maxG = getfield_or(opts, 'maxGussets', 40);

names = strings(0, 1); XYZ = zeros(0, 3); grp = strings(0, 1); pnote = strings(0, 1); used = false(0, 1);
rows = strings(0, 1); nNode = 0;

% ------------------------------------------------------------------ points
G = @(n) V.(n); sp = @(p, s) p .* [1 s 1]; SIDES = {'_L', 1; '_R', -1};
hp = {'FLFAI','PICKUP';'FLRAI','PICKUP';'FUFAI','PICKUP';'FURAI','PICKUP';'TRI','PICKUP';'RLFAI','PICKUP'; ...
      'RLRAI','PICKUP';'RUFAI','PICKUP';'RURAI','PICKUP';'RTLI','PICKUP';'FBCP','ACTUATION';'FDCP','ACTUATION'; ...
      'RBCP','ACTUATION';'RDCP','ACTUATION';'FLBJO','OUTBOARD';'FUBJO','OUTBOARD';'TRO','OUTBOARD';'FPRO','OUTBOARD'; ...
      'RLBJO','OUTBOARD';'RUBJO','OUTBOARD';'RTLO','OUTBOARD';'RPRO','OUTBOARD';'FBCPR','ACTUATION'; ...
      'FBCDA','ACTUATION';'RBCPR','ACTUATION';'RBCDA','ACTUATION';'FWC','WHEEL';'RWC','WHEEL'};
for k = 1:size(hp, 1)
    n = hp{k, 1}; if ~isfield(V, [n '_X']), continue, end
    p = [G([n '_X']) G([n '_Y']) G([n '_Z'])];
    for s = 1:2, addPoint(string([n SIDES{s, 1}]), hp{k, 2}, sp(p, SIDES{s, 2}), ""); end
end
for n = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D', 'ENG_CG', 'SPR', 'DIFF'}
    if isfield(V, [n{1} '_X']), addPoint(string(n{1}), "MOUNT", [G([n{1} '_X']) G([n{1} '_Y']) G([n{1} '_Z'])], "engine / diff (team CAD)"); end
end
st = FM.stations; stN = {'BT','BH_TOP';'BB','BH_BOT';'F1','FH_BASE';'F8','FH_USIS';'M1','MH_BASE';'M8','MH_USIS'; ...
                         'PB','POST_BASE';'PT','POST_TOP';'FUp','FH_FBHS_UP'};
for k = 1:size(stN, 1)
    for s = 1:2, addPoint(string([stN{k, 2} SIDES{s, 1}]), "STATION", sp(st.(stN{k, 1}), SIDES{s, 2}), ""); end
end
% hoop control nodes (rebuilt from the variables exactly as frameMacroModel / the rev F macro build them)
fx = G('FH_X'); fy = G('FH_Y'); fz0 = G('FH_BASE_Z'); ft = G('FH_ZTOP'); fr = G('FH_R'); fhbz = G('FHB_Z');
yc = fy - fr; zc = ft - fr; fhby = yc + sqrt(max(fr^2 - (fhbz - zc)^2, 0));
mhx0 = G('MH_X'); mhy = G('MH_Y'); mz0 = G('MH_BASE_Z'); mzt = G('MH_ZTAPER'); myb = G('MH_YBEND');
mzb = G('MH_ZBEND'); mr = G('MH_R'); lean = deg2rad(getfield_or(V, 'MH_LEAN', 0)); cl = cos(lean);
MHP = @(y, ws) [mhx0 + ws * sin(lean), y, mz0 + ws * cl];
wst = (mzt - mz0) / cl; wsb = (mzb - mz0) / cl;
ul = hypot(mhy - myb, wsb - wst); uy = -(mhy - myb) / ul; uz = (wsb - wst) / ul;
cth = -uy; thM = acos(cth); ny = -1 - cth * uy; nz = -cth * uz; nl = hypot(ny, nz); ny = ny / nl; nz = nz / nl;
p2y = myb + mr * (sin(thM) * uy + (1 - cth) * ny); p2w = wsb + mr * (sin(thM) * uz + (1 - cth) * nz);
tq = (p2w - wsb) / uz; Qy = myb + tq * uy;                % MH corner: slanted leg x top line
tangentErr = abs(abs(tq) - abs(Qy - p2y));               % equal tangent lengths <=> the arc is a true fillet
bz = G('MH_BRACE_Z'); MHXf = @(z) mhx0 + (z - mz0) * tan(lean);
MHYf = @(z) (z <= mzt) * mhy + (z > mzt) * (mhy - (mhy - myb) * (z - mzt) / (mzb - mzt));
for s = 1:2
    sg = SIDES{s, 2}; sf = SIDES{s, 1};
    addPoint("FH_CORNER" + sf, "STATION", [fx sg * fy ft], "FH control corner (bend R " + fr + ")");
    addPoint("FH_BRACE" + sf, "STATION", [fx sg * fhby fhbz], "FH brace node on the FH bend");
    addPoint("MH_TAPER" + sf, "STATION", MHP(sg * mhy, wst), "MH taper kink (shoulder-harness bar)");
    addPoint("MH_CORNER" + sf, "STATION", MHP(sg * Qy, p2w), "MH control corner (bend R " + mr + ")");
    addPoint("MH_BRACE" + sf, "STATION", [MHXf(bz) sg * MHYf(bz) bz], "MH brace node");
end
% tab feet (frameMacroModel splits the tube there, so each foot is an FE node)
fn = fieldnames(FM.loadFoot);
for k = 1:numel(fn)
    n = fn{k}; tok = regexp(n, '^(.*)_(L|R)$', 'tokens', 'once');
    if isempty(tok), continue, end
    addPoint(string([tok{1} '_TF_' tok{2}]), "NODE", FM.loadFoot.(n), "tab foot of " + tok{1});
end

% ------------------------------------------------------------------ members
sizeOf = @(nm) schedRow(S, nm);
nMem = 0; offLine = 0; skipped = strings(0, 1);
for m = 1:height(FM.members)
    nm = string(FM.members.name{m}); role = string(FM.members.role{m});
    if role == "engine" || any(nm == ["Front Hoop", "Main Hoop"]), continue, end
    r = sizeOf(nm);
    if r.removed, skipped(end + 1) = nm; continue, end %#ok<AGROW>
    e = FM.elMember == m; nd = unique(FM.E(e, :)); Q = FM.X(nd, :);
    if size(Q, 1) < 2, skipped(end + 1) = nm + " (merged: no elements of its own)"; continue, end %#ok<AGROW> 5 Nov: e.g. the MH lower-pickup lateral when RLFAI sits on the MH base
    [i, j] = farthestPair(Q);
    a = Q(i, :); b = Q(j, :); u = (b - a) / norm(b - a);
    dev = max(vecnorm((Q - a) - ((Q - a) * u') * u, 2, 2));
    if dev > 1, offLine = offLine + 1; end
    na = nameAt(a); nb = nameAt(b);
    cls = r.cls; if cls == "", cls = string(FM.members.ruleClass{m}); end
    nMem = nMem + 1;
    rows(end + 1) = sprintf('MEMBER,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s', clean(nm), na, nb, role, cls, num(r.od), num(r.wall), ...
        FM.members.mandatory(m), num(r.us), num(r.ub), clean(string(FM.members.application{m}))); %#ok<AGROW>
end
for hn = ["Front Hoop", "Main Hoop"]
    r = sizeOf(hn);
    if hn == "Front Hoop"
        poly = sprintf('%s:0;%s:%g;%s:%g;%s:0', nameAt(st.F1), "FH_CORNER_L", fr, "FH_CORNER_R", fr, nameAt(sp(st.F1, -1)));
        app = "FS T 3.10 Front Hoop";
    else
        poly = sprintf('%s:0;%s:0;%s:%g;%s:%g;%s:0;%s:0', nameAt(MHP(mhy, 0)), "MH_TAPER_L", "MH_CORNER_L", mr, ...
            "MH_CORNER_R", mr, "MH_TAPER_R", nameAt(MHP(-mhy, 0)));
        app = "FS T 3.9 Main Hoop";
    end
    markUsed(poly);
    rows(end + 1) = sprintf('HOOP,%s,hoop,A,%s,%s,%s,%s,%s,%s', clean(hn), num(r.od), num(r.wall), poly, num(r.us), num(r.ub), app); %#ok<AGROW>
end

% ------------------------------------------------------------------ links (reference centrelines)
lk = {'FL_FRONT','FLFAI','FLBJO';'FL_REAR','FLRAI','FLBJO';'FU_FRONT','FUFAI','FUBJO';'FU_REAR','FURAI','FUBJO'; ...
      'F_TIEROD','TRI','TRO';'F_PUSHROD','FPRO','FBCPR';'F_DAMPER','FDCP','FBCDA';'F_ROCKER_A','FBCP','FBCPR'; ...
      'F_ROCKER_B','FBCP','FBCDA';'F_ROCKER_C','FBCPR','FBCDA';'RL_FRONT','RLFAI','RLBJO';'RL_REAR','RLRAI','RLBJO'; ...
      'RU_FRONT','RUFAI','RUBJO';'RU_REAR','RURAI','RUBJO';'R_TOELINK','RTLI','RTLO';'R_PUSHROD','RPRO','RBCPR'; ...
      'R_DAMPER','RDCP','RBCDA';'R_ROCKER_A','RBCP','RBCPR';'R_ROCKER_B','RBCP','RBCDA';'R_ROCKER_C','RBCPR','RBCDA'; ...
      'F_UPRIGHT','FLBJO','FUBJO';'R_UPRIGHT','RLBJO','RUBJO'};
lrows = strings(0, 1);
for k = 1:size(lk, 1)
    for s = 1:2
        a = string(lk{k, 2}) + SIDES{s, 1}; b = string(lk{k, 3}) + SIDES{s, 1};
        if any(names == a) && any(names == b)
            used(names == a) = true; used(names == b) = true;
            lrows(end + 1) = sprintf('LINK,%s%s,%s,%s,%s', lk{k, 1}, SIDES{s, 1}, a, b, ...
                ternary(startsWith(lk{k, 1}, {'F_ROCKER', 'R_ROCKER', 'F_PUSH', 'R_PUSH', 'F_DAMP', 'R_DAMP'}), "ACTUATION", "SUSPENSION")); %#ok<AGROW>
        end
    end
end

% ------------------------------------------------------------------ tabs
% bolt axis: wishbone pickups pivot about the line through the arm's two inboard points; rocker pivots about the
% solved rocker axis; two-force links (toe link, damper) leave it blank -> the macro takes link x host tube, which
% puts the link load and the host tube both in the tab plane (in-plane bearing load, longest weld)
piv = {'FLFAI','FLFAI','FLRAI';'FLRAI','FLFAI','FLRAI';'FUFAI','FUFAI','FURAI';'FURAI','FUFAI','FURAI'; ...
       'RLFAI','RLFAI','RLRAI';'RLRAI','RLFAI','RLRAI';'RUFAI','RUFAI','RURAI';'RURAI','RUFAI','RURAI'};
trows = strings(0, 1); tabSkip = strings(0, 1);
tabList = {'FLFAI','RODEND','FLBJO';'FLRAI','RODEND','FLBJO';'FUFAI','RODEND','FUBJO';'FURAI','RODEND','FUBJO'; ...
           'RLFAI','RODEND','RLBJO';'RLRAI','RODEND','RLBJO';'RUFAI','RODEND','RUBJO';'RURAI','RODEND','RUBJO'; ...
           'RTLI','RODEND','RTLO';'TRI','RACK','TRO';'FBCP','ROCKER','FBCPR';'RBCP','ROCKER','RBCPR';'FDCP','DAMPER','FBCDA';'RDCP','DAMPER','RBCDA'};
for k = 1:size(tabList, 1)
    n = tabList{k, 1};
    for s = 1:2
        sf = SIDES{s, 1}; sg = SIDES{s, 2};
        if ~isfield(FM.loadFoot, [n sf]), tabSkip(end + 1) = string(n) + sf; continue, end %#ok<AGROW>
        foot = nameAt(FM.loadFoot.([n sf]));
        ax = [NaN NaN NaN];
        ip = find(strcmp(piv(:, 1), n), 1);
        if ~isempty(ip)
            a = sp([G([piv{ip, 2} '_X']) G([piv{ip, 2} '_Y']) G([piv{ip, 2} '_Z'])], sg);
            b = sp([G([piv{ip, 3} '_X']) G([piv{ip, 3} '_Y']) G([piv{ip, 3} '_Z'])], sg);
            ax = (b - a) / norm(b - a);
        elseif strcmp(n, 'FBCP') && isfield(V, 'FBCAX_X'), ax = sp([G('FBCAX_X') G('FBCAX_Y') G('FBCAX_Z')], sg);
        elseif strcmp(n, 'RBCP') && isfield(V, 'RBCAX_X'), ax = sp([G('RBCAX_X') G('RBCAX_Y') G('RBCAX_Z')], sg);
        end
        trows(end + 1) = sprintf('TAB,%s%s,%s,%s,%s,%s,%s,%s%s,', n, sf, foot, num(ax(1)), num(ax(2)), num(ax(3)), ...
            tabList{k, 2}, tabList{k, 3}, sf); %#ok<AGROW>
    end
end

% ------------------------------------------------------------------ gussets at the fatigue hotspots
grows = strings(0, 1); gkey = strings(0, 1);
if ~isempty(H)
    for h = 1:height(H)
        if ~strcmpi(H.governs(h), "fatigue"), continue, end
        hot = string(H.member(h));
        for endp = {[H.nodeA_mm_1(h) H.nodeA_mm_2(h) H.nodeA_mm_3(h)], [H.nodeB_mm_1(h) H.nodeB_mm_2(h) H.nodeB_mm_3(h)]}
            [~, n0] = min(vecnorm(FM.X - endp{1}, 2, 2));
            if norm(FM.X(n0, :) - endp{1}) > 2, continue, end
            inc = find(any(FM.E == n0, 2));
            mi = FM.elMember(inc); nmI = string(FM.members.name(mi));
            hotEl = inc(nmI == hot); othEl = inc(nmI ~= hot & ~strcmp(FM.members.role(mi), 'engine'));
            best = inf; pick = "";
            for a1 = hotEl', for a2 = othEl'
                d1 = elDir(FM, a1, n0); d2 = elDir(FM, a2, n0); ang = acosd(max(min(d1 * d2', 1), -1));
                if ang >= 30 && ang <= 150 && ang < best, best = ang; pick = string(FM.members.name{FM.elMember(a2)}); end
            end, end
            if pick == "", continue, end
            nodeNm = nameAt(FM.X(n0, :)); pr = sort([clean(hot) clean(pick)]); key = nodeNm + "|" + pr(1) + "|" + pr(2);
            if any(gkey == key), continue, end
            gkey(end + 1) = key; %#ok<AGROW>
            grows(end + 1) = sprintf('GUSSET,%s,%s,%s,%g,', nodeNm, clean(hot), clean(pick), gLeg); %#ok<AGROW>
            if numel(grows) >= maxG, break, end
        end
    end
end

% no FEA yet (MR002F): gusset the frame node that carries each suspension tab - the README rule "gusset each tab
% into the node". At the nearest node (<= 40 mm from the foot) where two or more tubes meet, gusset the tab's host
% tube to the member meeting it at the sharpest angle in 30-150 deg (sharpest = shortest load path for bending).
if isempty(H)
    tf = fieldnames(FM.loadFoot);
    for q = 1:numel(tf)
        if startsWith(tf{q}, {'ENG_', 'DIFF'}), continue, end
        p0 = FM.loadFoot.(tf{q}); dN = vecnorm(FM.X - p0, 2, 2); [~, ord] = sort(dN);
        [~, hostEl] = min(arrayfun(@(e) segDist(FM, e, p0), 1:size(FM.E, 1)));
        host = string(FM.members.name{FM.elMember(hostEl)});
        for n0 = ord'
            if dN(n0) > 40, break, end
            inc = find(any(FM.E == n0, 2)); mi = FM.elMember(inc); nmI = string(FM.members.name(mi));
            keep = ~strcmp(FM.members.role(mi), 'engine'); inc = inc(keep); nmI = nmI(keep);
            if numel(unique(nmI)) < 2 || ~any(nmI == host), continue, end
            best = inf; pick = "";
            for a1 = inc(nmI == host)', for a2 = inc(nmI ~= host)'
                d1 = elDir(FM, a1, n0); d2 = elDir(FM, a2, n0); ang = acosd(max(min(d1 * d2', 1), -1));
                if ang >= 30 && ang <= 150 && ang < best, best = ang; pick = string(FM.members.name{FM.elMember(a2)}); end
            end, end
            if pick == "", continue, end
            nodeNm = nameAt(FM.X(n0, :)); pr = sort([clean(host) clean(pick)]); key = nodeNm + "|" + pr(1) + "|" + pr(2);
            if ~any(gkey == key) && numel(grows) < maxG
                gkey(end + 1) = key; %#ok<AGROW>
                grows(end + 1) = sprintf('GUSSET,%s,%s,%s,%g,', nodeNm, clean(host), clean(pick), gLeg); %#ok<AGROW>
            end
            break
        end
    end
end

% ------------------------------------------------------------------ driver / Percy inputs
hip = [G('DRV_HIP_X') G('DRV_HIP_Z')]; sh = [G('DRV_SH_X') G('DRV_SH_Z')]; hd = [G('DRV_HEAD_X') G('DRV_HEAD_Z')];
seat = atan2d(sh(1) - hip(1), sh(2) - hip(2)); neck = atan2d(hd(1) - sh(1), hd(2) - sh(2));
rFH = sizeOf("Front Hoop"); rMH = sizeOf("Main Hoop");
fhR = rFH.od / 2; if isnan(fhR), fhR = G('TUBE_OD') / 2; end
mhR = rMH.od / 2; if isnan(mhR), mhR = G('TUBE_OD') / 2; end
addPoint("PEDAL_FACE", "DRIVER", [G('DRV_TOE_X') 0 G('DRV_TOE_Z')], "rearmost pedal actuation face = Percy toe point (frameStations pedal box)");
addPoint("FH_TOP", "DRIVER", [fx 0 ft + fhR], "Front Hoop top surface on the centreline");
addPoint("MH_TOP", "DRIVER", MHP(0, p2w + mhR), "Main Hoop top surface on the centreline (leaned plane)");
addPoint("MHB_LOW", "DRIVER", [st.PT(1) 0 st.PT(3)], "lower end of the Main Hoop bracing (rear post top)");
addPoint("HARNESS_BAR", "DRIVER", [MHXf(mzt) 0 mzt], "shoulder-harness bar centreline");
if isfield(V, 'SW_TOP_X')
    addPoint("SW_TOP", "DRIVER", [G('SW_TOP_X') 0 G('SW_TOP_Z')], "steering-wheel rim top");
    addPoint("SW_BOT", "DRIVER", [G('SW_BOT_X') 0 G('SW_BOT_Z')], "steering-wheel rim bottom");
end
used(names == "PEDAL_FACE" | names == "FH_TOP" | names == "MH_TOP" | names == "MHB_LOW" | names == "HARNESS_BAR" | ...
     names == "SW_TOP" | names == "SW_BOT") = true;
used(grp == "WHEEL" | grp == "PICKUP" | grp == "OUTBOARD" | grp == "ACTUATION" | grp == "MOUNT") = true;

% ------------------------------------------------------------------ write
prm = { ...
 'WHEELBASE', G('RWC_X') - G('FWC_X'), 'SimSuite (RWC_X - FWC_X)'; ...
 'TRACK_F', 2 * G('FWC_Y'), 'SimSuite (2 FWC_Y)'; 'TRACK_R', 2 * G('RWC_Y'), 'SimSuite (2 RWC_Y)'; ...
 'TYRE_RL', G('FWC_Z'), 'loaded radius = wheel-centre height'; ...
 'PERCY_HIP_X', hip(1), 'SimSuite driver block (DRV_HIP)'; 'PERCY_HIP_Z', hip(2), 'SimSuite driver block (DRV_HIP)'; ...
 'PERCY_SEATBACK_DEG', seat, 'hip->shoulder line from vertical (Percy v2; MR003_REF.STEP)'; ...
 'PERCY_NECK_DEG', neck, 'shoulder->head line from vertical (Percy v2; MR003_REF.STEP)'; ...
 'PERCY_SH_X', sh(1), 'cross-check only'; 'PERCY_SH_Z', sh(2), 'cross-check only'; ...
 'PERCY_HEAD_X', hd(1), 'cross-check only'; 'PERCY_HEAD_Z', hd(2), 'cross-check only'; ...
 'PAD_T', getfield_or(V, 'PAD_T', 40), 'head-restraint pad (FS T 5.7.2 >= 40)'; ...
 'RE_BORE', 7.9375, 'Aurora MM-5 bore 5/16 in'; 'RE_BALL_W', 11.1125, 'Aurora MM-5 length through bore 0.4375 in'; ...
 'RE_HOUSING_W', 8.7376, 'Aurora MM-5 housing width 0.344 in'; 'RE_HEAD_D', 22.225, 'Aurora MM-5 head 7/8 in'; ...
 'RE_ULT_N', 12384, 'Aurora MM-5 ultimate radial static 2784 lbf'; 'RE_MISALIGN_DEG', 14, 'Aurora MM-5 misalignment'; ...
 'SY_WELD', 180, 'FS T 3.2.4 welded yield'; 'SU_WELD', 300, 'FS T 3.2.4 welded ultimate'; ...
 'GUSSET_LEG', gLeg, 'EN 1993-1-9 Table 8.4 detail 1 (50 < L <= 80 mm -> FAT 71)'};
for rk = {'F', 'FRP1', 'FRP2', 'FROCKER'; 'R', 'RRP1', 'RRP2', 'RROCKER'}'
    if isfield(V, [rk{2} '_X']) && isfield(V, [rk{3} '_X'])
        gp = norm([G([rk{2} '_X']) G([rk{2} '_Y']) G([rk{2} '_Z'])] - [G([rk{3} '_X']) G([rk{3} '_Y']) G([rk{3} '_Z'])]);
        prm(end + 1, :) = {[rk{1} 'ROCKER_GAP'], gp, sprintf('%s-%s rocker pivot bearing ends = clevis inner faces', rk{2}, rk{3})}; %#ok<AGROW>
    end
end
% package envelopes for MR002F_4_Components (only what the SimSuite exports; nothing invented)
for nm = {'ENGBOX_X0','ENGBOX_X1','ENGBOX_Y','ENGBOX_Z0','ENGBOX_Z1','DIFF_X','DIFF_Y','DIFF_Z','DIFF_HALF', ...
          'PEDAL_X0','PEDAL_X1','PEDAL_Y','PEDAL_Z0','PEDAL_Z1','RACK_LAT_X','RACK_LAT_Z','TRI_Y','SPR_X','SPR_Y','SPR_Z'}
    if isfield(V, nm{1}), prm(end + 1, :) = {nm{1}, V.(nm{1}), 'SimSuite package variable'}; end %#ok<AGROW>
end
prm(end + 1, :) = {'TYRE_OD', 20.0 * 25.4, 'Hoosier 20.0x7.5-13 R35B (team tyre)'};
prm(end + 1, :) = {'TYRE_W', 7.5 * 25.4, 'Hoosier 20.0x7.5-13 section width'};
prm(end + 1, :) = {'RIM_D', 13 * 25.4, '13 in rim (team)'};
fid = fopen(csvFile, 'w'); c = onCleanup(@() fclose(fid));
fprintf(fid, '# %s skeleton export (SimSuite -> SolidWorks), cad/exportSkeletonCSV.m, %s\n', car, datestr(now, 'yyyy-mm-dd HH:MM'));
fprintf(fid, '# frame: origin front-axle centre on the ground, X rearward, Y left, Z up, mm; both sides explicit (_L/_R)\n');
fprintf(fid, 'META,car,%s\nMETA,source,%s\nMETA,ruleset,FS2027\nMETA,units,mm\n', car, strrep(varFile, ',', ' '));
for k = 1:size(prm, 1), fprintf(fid, 'PARAM,%s,%.6g,%s\n', prm{k, :}); end
for k = 1:numel(names)
    if ~used(k), continue, end
    fprintf(fid, 'POINT,%s,%s,%.4f,%.4f,%.4f,%s\n', names(k), grp(k), XYZ(k, :), strrep(pnote(k), ',', ';'));
end
fprintf(fid, '%s\n', lrows, rows, trows, grows);
out = struct('file', csvFile, 'points', sum(used), 'members', nMem, 'hoops', 2, 'tabs', numel(trows), ...
    'gussets', numel(grows), 'links', numel(lrows), 'membersOffLine', offLine, 'removedSkipped', skipped, ...
    'tabsSkipped', tabSkip, 'mhFilletCheck_mm', tangentErr, 'snaps', FM.snaps);

% ================================================================== nested helpers
    function addPoint(nm, g, p, nt)
        if any(names == nm), return, end
        names(end + 1, 1) = nm; XYZ(end + 1, :) = p; grp(end + 1, 1) = g; pnote(end + 1, 1) = nt; used(end + 1, 1) = false;
    end
    function nm = nameAt(p)
        d = vecnorm(XYZ - p, 2, 2);
        [dm, k0] = min(d);
        if ~isempty(dm) && dm < 0.5, nm = names(k0); used(k0) = true; return, end
        nNode = nNode + 1; nm = string(sprintf('N%03d', nNode));
        addPoint(nm, "NODE", p, ""); used(end) = true;
    end
    function markUsed(poly)
        parts = split(string(poly), ';');
        for q = 1:numel(parts), nm = extractBefore(parts(q) + ":", ":"); used(names == nm) = true; end
    end
end

% ====================================================================== local functions
function r = schedRow(S, nm)
r = struct('od', NaN, 'wall', NaN, 'cls', "", 'us', NaN, 'ub', NaN, 'removed', false);
if isempty(S), return, end
vn = S.Properties.VariableNames;
if any(strcmp(vn, 'member')), key = S.member; else, key = S.name; end
k = find(key == nm, 1); if isempty(k), return, end
r.cls = string(S.ruleClass(k));
if any(strcmp(vn, 'od_mm'))                                  % MR005 schema: mm sizes + utilisations
    r.od = S.od_mm(k); r.wall = S.wall_mm(k);
    r.us = S.stressRatio(k); r.ub = S.bucklingRatio(k); r.removed = S.removed(k) ~= 0;
elseif any(strcmp(vn, 'sku'))                                % MR002F schema: SKU "OD x wall" in inches
    t = sscanf(char(S.sku(k)), '%fx%f');
    if numel(t) == 2, r.od = 25.4 * t(1); r.wall = 25.4 * t(2); end
end
if r.cls == "-", r.cls = "NS"; end
end

function [i, j] = farthestPair(Q)
best = -1; i = 1; j = 1;
for a = 1:size(Q, 1), for b = a + 1:size(Q, 1)
    d = norm(Q(a, :) - Q(b, :)); if d > best, best = d; i = a; j = b; end
end, end
end

function d = segDist(FM, e, p)
a = FM.X(FM.E(e, 1), :); b = FM.X(FM.E(e, 2), :); ab = b - a;
t = max(0, min(1, ((p - a) * ab') / (ab * ab'))); d = norm(p - (a + t * ab));
end

function d = elDir(FM, e, n0)
o = FM.E(e, :); o = o(o ~= n0); d = FM.X(o(1), :) - FM.X(n0, :); d = d / norm(d);
end

function s = num(x)
if isempty(x) || isnan(x), s = ''; else, s = sprintf('%.6g', x); end
end

function s = clean(s)
s = strrep(strrep(strtrim(string(s)), ',', ';'), ' ', '_');
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end

function V = readVars(f)
txt = fileread(f); tok = regexp(txt, '"([^"]+)"\s*=\s*([-\d.eE+]+)', 'tokens');
V = struct(); for k = 1:numel(tok), V.(tok{k}{1}) = str2double(tok{k}{2}); end
end
