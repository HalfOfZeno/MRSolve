function out = bfeExportSkeleton(F, S, car, csvFile, opts)
% SHADOW (runs/_dev/frame2, 17 Nov 2026): single-member nodes (engine-boss ends) no longer crash the gusset loop (for q = 0x1 ran once).
%BFEEXPORTSKELETON MRSolve -> SolidWorks skeleton CSV for the MR003 frame on the rebuilt beam FE (16 Nov 2026). Same
% tagged records as cad/exportSkeletonCSV (the macro chain _1_Skeleton -> _2_Weldment -> _3_TabsGussets reads them):
%   META,key,value                                   PARAM,NAME,value,source
%   POINT,NAME,GROUP,x,y,z,note                      GROUP: WHEEL PICKUP OUTBOARD ACTUATION MOUNT STATION NODE DRIVER
%   LINK,NAME,POINT_A,POINT_B,GROUP                  MEMBER,NAME,NODE_A,NODE_B,ROLE,CLASS,OD,WALL,MANDATORY,U_STATIC,U_BUCKLING,APPLICATION
%   HOOP,NAME,ROLE,CLASS,OD,WALL,POLYGON,U_STATIC,U_BUCKLING,APPLICATION      POLYGON = NODE:R;NODE:R;... (R = bend radius)
%   TAB,PICKUP,FOOT_NODE,AX,AY,AZ,KIND,LINK_TO,LOAD_N                       GUSSET,NODE,MEMBER_A,MEMBER_B,LEG_MM,T_MM
%
%   out = bfeExportSkeleton(F, S, car, csvFile)
%   out = bfeExportSkeleton(F, S, car, csvFile, opts)
%     F    bfeBuild frame (nodes, members, tube sections, classes, notes in F.note if present)
%     S    frameStations (hoop control polygons, driver, steering wheel, engine / diff packages)
%     car  the car with the Step 7 hardpoints (carHardpoints)
%     opts.SR        bfeStrengthScreen result: U_STATIC per member, LOAD_N per tab, gussets at the hot ends
%     opts.tabNode   struct pickup -> frame node name (default: nearest frame node; pickups-first puts them on nodes)
%     opts.gussetLeg 80 mm (EN 1993-1-9 Table 8.4 detail 1: 50 < L <= 80 keeps FAT 71), opts.gussetT 1.6 mm
%     opts.meta      struct of extra META rows (run ids, spec)
% Naming: frame node 'X' -> 'X_L', 'X_' -> 'X_R'; centre nodes (Y = 0) keep their name. Hardpoints: FLFAI_L etc.
% Hoops: one HOOP row each, polygon = base, (taper kink), top corners (virtual sharps with the station bend radius),
% mirror; the frame nodes on the hoops are POINT rows the members land on.
if nargin < 5 || isempty(opts), opts = struct(); end
SR = getfield_or(opts, 'SR', []); gLeg = getfield_or(opts, 'gussetLeg', 80); gT = getfield_or(opts, 'gussetT', 1.6);
fname = @(n) nodeName(n, F);
names = strings(0, 1); XYZ = zeros(0, 3); grp = strings(0, 1); note = strings(0, 1);
    function addPoint(nm, g, p, nt)
        if any(names == nm), return, end
        names(end + 1, 1) = nm; XYZ(end + 1, :) = p(:)'; grp(end + 1, 1) = g; note(end + 1, 1) = nt;
    end
% ---------------------------------------------------------------- frame nodes
for n = 1:numel(F.names), addPoint(fname(F.names{n}), "NODE", F.X(n, :), "frame node (beam FE)"); end
% ---------------------------------------------------------------- hardpoints (both sides)
[hpF, hpR] = carHardpoints(car); HP = struct();
for ax = {'F', hpF; 'R', hpR}'
    p = ax{1}; hp = ax{2}; T = struct();
    T.([p 'UFAI']) = hp.upper.legPoints(1, :); T.([p 'URAI']) = hp.upper.legPoints(2, :);
    T.([p 'LFAI']) = hp.lower.legPoints(1, :); T.([p 'LRAI']) = hp.lower.legPoints(2, :);
    T.([p 'UBJO']) = hp.upper.ballJoint0(:)'; T.([p 'LBJO']) = hp.lower.ballJoint0(:)';
    if p == 'F', T.TRI = hp.tie.inner0(:)'; T.TRO = hp.tie.outer0(:)'; else, T.RTLI = hp.tie.inner0(:)'; T.RTLO = hp.tie.outer0(:)'; end
    if isfield(hp, 'bellcrank')
        T.([p 'BCP']) = hp.bellcrank.pivot(:)'; T.([p 'BCPR']) = hp.bellcrank.pushrodArmPoint0(:)'; T.([p 'BCDA']) = hp.bellcrank.damperArmPoint0(:)';
        T.([p 'PRO']) = hp.pushrod.inboardOnArm(:)'; T.([p 'DCP']) = hp.damper.chassisPoint(:)';
        HP.([p 'BCAX']) = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir);
    end
    T.([p 'WC']) = hp.wheel.center0(:)';
    f = fieldnames(T);
    for k = 1:numel(f), HP.(f{k}) = T.(f{k}); end
end
gOf = @(n) groupOf(n);
hpn = setdiff(fieldnames(HP), {'FBCAX', 'RBCAX'});
for k = 1:numel(hpn)
    for sd = {'_L', 1; '_R', -1}'
        addPoint(string([hpn{k} sd{1}]), gOf(hpn{k}), HP.(hpn{k}) .* [1 sd{2} 1], "Step 7 hardpoint");
    end
end
% packages and driver (cross-checks for the CAD)
addPoint("ENG_COM", "MOUNT", S.engine.com, "engine centre of mass (posed)");
addPoint("SPR", "MOUNT", S.engine.spr, "countershaft sprocket centre");
addPoint("DIFF", "MOUNT", [S.diff.x S.diff.y S.diff.z], "diff centre");
addPoint("PERCY_HIP", "DRIVER", [S.driver.hip(1) 0 S.driver.hip(2)], "Percy hip (T 4.3)");
addPoint("PERCY_SH", "DRIVER", [S.driver.sh(1) 0 S.driver.sh(2)], "Percy shoulder");
addPoint("PERCY_HEAD", "DRIVER", [S.driver.head(1) 0 S.driver.head(2)], "Percy head centre (r 150)");
addPoint("PEDAL_FACE", "DRIVER", [S.driver.toe(1) 0 S.driver.toe(2)], "rearmost pedal face = Percy toe point");
addPoint("SW_TOP", "DRIVER", [S.sw.top(1) 0 S.sw.top(2)], "steering-wheel rim top");
addPoint("SW_BOT", "DRIVER", [S.sw.bot(1) 0 S.sw.bot(2)], "steering-wheel rim bottom");
addPoint("HARNESS_BAR", "DRIVER", [S.harness(1) 0 S.harness(2)], "shoulder-harness bar centreline (stations)");
% ---------------------------------------------------------------- hoops: control polygons
od = @(e) F.D(e); wall = @(e) F.t(e);
isHoopE = strcmp(F.cls(:), 'hoop');
eFH = find(isHoopE & startsWith(F.lab(:), 'F'), 1); eMH = find(isHoopE & startsWith(F.lab(:), 'M1'), 1);
rows = strings(0, 1);
fx = S.fh.x; fy = S.fh.y; fb = S.fh.baseZ; ft = S.fh.topZ; fr = S.fh.r;
addPoint("FH_CORNER_L", "STATION", [fx fy ft], "FH control corner (bend R " + fr + ")");
addPoint("FH_CORNER_R", "STATION", [fx -fy ft], "FH control corner (bend R " + fr + ")");
polyFH = sprintf('%s:0;FH_CORNER_L:%g;FH_CORNER_R:%g;%s:0', fname('F1'), fr, fr, fname('F1_'));
rows(end + 1) = sprintf('HOOP,Front Hoop,hoop,%s,%s,%s,%s,%s,,FS T 3.10 Front Hoop', F.tube{eFH}, num(od(eFH)), num(wall(eFH)), polyFH, uOf("F"));
mh = S.mh; ln = mh.lean; c = cosd(ln); s = sind(ln);
P = @(y, w) [mh.x + w * s, y, mh.baseZ + w * c];
wT = (mh.zTaper - mh.baseZ) / c; wB = (mh.zBend - mh.baseZ) / c; wTop = mh.topWs;
yQ = mh.y + (mh.yBend - mh.y) * (wTop - wT) / (wB - wT);              % taper line x top line (virtual sharp)
rT = max(100, ceil(3 * od(eMH) / 5) * 5);                             % taper kink bend >= 3 OD (T 3.8.2)
addPoint("MH_TAPER_L", "STATION", P(mh.y, wT), "MH taper kink (bend R " + rT + ")"); addPoint("MH_TAPER_R", "STATION", P(-mh.y, wT), "MH taper kink");
addPoint("MH_CORNER_L", "STATION", P(yQ, wTop), "MH control corner (bend R " + mh.r + ")"); addPoint("MH_CORNER_R", "STATION", P(-yQ, wTop), "MH control corner");
polyMH = sprintf('%s:0;MH_TAPER_L:%g;MH_CORNER_L:%g;MH_CORNER_R:%g;MH_TAPER_R:%g;%s:0', fname('M1'), rT, mh.r, mh.r, rT, fname('M1_'));
rows(end + 1) = sprintf('HOOP,Main Hoop,hoop,%s,%s,%s,%s,%s,,FS T 3.9 Main Hoop (one piece; lean %.2f deg)', F.tube{eMH}, num(od(eMH)), num(wall(eMH)), polyMH, uOf("M"), ln);
% ---------------------------------------------------------------- members (the hoop chains are in the HOOP rows)
hoopChain = isHoopE & ~contains(F.lab(:), 'M3-M3_');
nMem = 0;
for e = 1:size(F.E, 1)
    if hoopChain(e), continue, end
    a = fname(F.names{F.E(e, 1)}); b = fname(F.names{F.E(e, 2)});
    mand = ~strcmp(F.cls{e}, 'non-primary');
    app = F.cls{e}; if isfield(F, 'note') && numel(F.note) >= e && ~isempty(F.note{e}), app = F.note{e}; end
    rows(end + 1) = sprintf('MEMBER,%s-%s,%s,%s,%s,%s,%s,%s,%d,%s,,%s', a, b, a, b, F.cls{e}, F.tube{e}, num(od(e)), num(wall(e)), ...
        mand, uMember(F.lab{e}), clean(app)); %#ok<AGROW>
    nMem = nMem + 1;
end
% ---------------------------------------------------------------- links (reference centrelines)
lk = {'FL_FRONT','FLFAI','FLBJO';'FL_REAR','FLRAI','FLBJO';'FU_FRONT','FUFAI','FUBJO';'FU_REAR','FURAI','FUBJO'; ...
      'F_TIEROD','TRI','TRO';'F_PUSHROD','FPRO','FBCPR';'F_DAMPER','FDCP','FBCDA';'F_ROCKER_A','FBCP','FBCPR'; ...
      'F_ROCKER_B','FBCP','FBCDA';'F_ROCKER_C','FBCPR','FBCDA';'RL_FRONT','RLFAI','RLBJO';'RL_REAR','RLRAI','RLBJO'; ...
      'RU_FRONT','RUFAI','RUBJO';'RU_REAR','RURAI','RUBJO';'R_TOELINK','RTLI','RTLO';'R_PUSHROD','RPRO','RBCPR'; ...
      'R_DAMPER','RDCP','RBCDA';'R_ROCKER_A','RBCP','RBCPR';'R_ROCKER_B','RBCP','RBCDA';'R_ROCKER_C','RBCPR','RBCDA'; ...
      'F_UPRIGHT','FLBJO','FUBJO';'R_UPRIGHT','RLBJO','RUBJO'};
lrows = strings(0, 1);
for k = 1:size(lk, 1)
    for sd = {'_L', '_R'}
        a = string(lk{k, 2}) + sd{1}; b = string(lk{k, 3}) + sd{1};
        if any(names == a) && any(names == b)
            g = "SUSPENSION"; if contains(lk{k, 1}, {'ROCKER', 'PUSH', 'DAMP'}), g = "ACTUATION"; end
            lrows(end + 1) = sprintf('LINK,%s%s,%s,%s,%s', lk{k, 1}, sd{1}, a, b, g); %#ok<AGROW>
        end
    end
end
% ---------------------------------------------------------------- tabs: every chassis pickup on its frame node
tabList = {'FLFAI','RODEND','FLBJO';'FLRAI','RODEND','FLBJO';'FUFAI','RODEND','FUBJO';'FURAI','RODEND','FUBJO'; ...
           'RLFAI','RODEND','RLBJO';'RLRAI','RODEND','RLBJO';'RUFAI','RODEND','RUBJO';'RURAI','RODEND','RUBJO'; ...
           'RTLI','RODEND','RTLO';'TRI','RACK','TRO';'FBCP','ROCKER','FBCPR';'RBCP','ROCKER','RBCPR';'FDCP','DAMPER','FBCDA';'RDCP','DAMPER','RBCDA'};
piv = struct('FLFAI', {{'FLFAI', 'FLRAI'}}, 'FLRAI', {{'FLFAI', 'FLRAI'}}, 'FUFAI', {{'FUFAI', 'FURAI'}}, 'FURAI', {{'FUFAI', 'FURAI'}}, ...
             'RLFAI', {{'RLFAI', 'RLRAI'}}, 'RLRAI', {{'RLFAI', 'RLRAI'}}, 'RUFAI', {{'RUFAI', 'RURAI'}}, 'RURAI', {{'RUFAI', 'RURAI'}});
tn = getfield_or(opts, 'tabNode', struct()); trows = strings(0, 1); maxFoot = 0;
for k = 1:size(tabList, 1)
    n = tabList{k, 1}; if ~isfield(HP, n), continue, end
    for sd = {'_L', 1; '_R', -1}'
        p = HP.(n) .* [1 sd{2} 1]; key = [n sd{1}];
        if isfield(tn, key), ni = find(strcmp(F.names, tn.(key)), 1); else, [~, ni] = min(vecnorm(F.X - p, 2, 2)); end
        maxFoot = max(maxFoot, norm(F.X(ni, :) - p));
        axv = [NaN NaN NaN];
        if isfield(piv, n), a = HP.(piv.(n){1}) .* [1 sd{2} 1]; b = HP.(piv.(n){2}) .* [1 sd{2} 1]; axv = (b - a) / norm(b - a);
        elseif any(strcmp(n, {'FBCP', 'RBCP'})), axv = HP.([n(1) 'BCAX']) .* [1 sd{2} 1];
        end
        trows(end + 1) = sprintf('TAB,%s,%s,%s,%s,%s,%s,%s%s,%s', key, fname(F.names{ni}), num(axv(1)), num(axv(2)), num(axv(3)), ...
            tabList{k, 2}, tabList{k, 3}, sd{1}, loadOf(key)); %#ok<AGROW>
    end
end
% ---------------------------------------------------------------- gussets at the fatigue / static hot ends
grows = strings(0, 1);
if ~isempty(SR) && isfield(SR, 'fatigue') && ~isempty(SR.fatigue)
    hot = SR.fatigue.member(SR.fatigue.D > 0.5);
    if isfield(SR, 'static'), hot = union(hot, SR.static.member(SR.static.util > 0.8)); end
    for h = 1:numel(hot)
        e = find(strcmp(F.lab(:), hot{h}), 1); if isempty(e), continue, end
        for en = 1:2
            n0 = F.E(e, en); inc = find(any(F.E == n0, 2)); inc(inc == e) = [];
            d1 = F.X(F.E(e, 3 - en), :) - F.X(n0, :); d1 = d1 / norm(d1); best = inf; pick = 0;
            for q = reshape(inc, 1, [])
                o = F.E(q, F.E(q, :) ~= n0); d2 = F.X(o, :) - F.X(n0, :); d2 = d2 / norm(d2); ang = acosd(d1 * d2');
                if ang >= 30 && ang <= 150 && abs(ang - 90) < best, best = abs(ang - 90); pick = q; end
            end
            if pick > 0
                grows(end + 1) = sprintf('GUSSET,%s,%s,%s,%g,%g', fname(F.names{n0}), memName(e), memName(pick), gLeg, gT); %#ok<AGROW>
            end
        end
    end
    grows = unique(grows, 'stable');
end
% ---------------------------------------------------------------- write
eng = S.engine.box;
prm = {'WHEELBASE', HP.RWC(1) - HP.FWC(1), 'Step 7 (RWC_X - FWC_X)'; 'TRACK_F', 2 * HP.FWC(2), 'Step 7'; 'TRACK_R', 2 * HP.RWC(2), 'Step 7'; ...
    'TYRE_RL', HP.FWC(3), 'loaded radius = wheel-centre height'; 'SY_WELD', 180, 'FS T 3.2.4 welded yield'; 'SU_WELD', 300, 'FS T 3.2.4 welded ultimate'; ...
    'GUSSET_LEG', gLeg, 'EN 1993-1-9 Table 8.4 detail 1 (50 < L <= 80 mm -> FAT 71)'; 'GUSSET_T', gT, 'gusset sheet'; ...
    'RE_BORE', 8, 'M8 rod end, double shear (team spec; confirm part)'; 'TAB_T', getfield_or(getfield_or(SR, 'lugSpec', struct()), 't', 3), 'pickup tab thickness (bfeStrengthScreen lug check)'; ...
    'ENGBOX_X0', eng(1), 'engine box (posed)'; 'ENGBOX_X1', eng(4), ''; 'ENGBOX_Y', eng(5), ''; 'ENGBOX_Z0', eng(3), ''; 'ENGBOX_Z1', eng(6), ''; ...
    'DIFF_X', S.diff.x, 'diff centre'; 'DIFF_Y', S.diff.y, ''; 'DIFF_Z', S.diff.z, ''; 'DIFF_HALF', S.diff.half, ''; ...
    'MH_LEAN_DEG', S.mh.lean, 'main hoop lean (stations)'; 'FH_R', S.fh.r, 'FH top corner bend radius'; 'MH_R', S.mh.r, 'MH top corner bend radius'; ...
    'TYRE_OD', 2 * HP.FWC(3), 'loaded'; 'RIM_D', 13 * 25.4, '13 in Keizer'};
fid = fopen(csvFile, 'w'); cl = onCleanup(@() fclose(fid));
fprintf(fid, '# MR003 skeleton export (MRSolve beam FE -> SolidWorks), cad/bfeExportSkeleton.m, %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
fprintf(fid, '# frame: origin front-axle centre on the ground, X rearward, Y left, Z up, mm; both sides explicit (_L/_R)\n');
fprintf(fid, 'META,car,MR003\nMETA,ruleset,FS2027\nMETA,units,mm\n');
mt = getfield_or(opts, 'meta', struct()); f = fieldnames(mt); for k = 1:numel(f), fprintf(fid, 'META,%s,%s\n', f{k}, clean(string(mt.(f{k})))); end
for k = 1:size(prm, 1), fprintf(fid, 'PARAM,%s,%.6g,%s\n', prm{k, 1}, prm{k, 2}, clean(prm{k, 3})); end
for k = 1:numel(names), fprintf(fid, 'POINT,%s,%s,%.4f,%.4f,%.4f,%s\n', names(k), grp(k), XYZ(k, :), clean(note(k))); end
fprintf(fid, '%s\n', lrows, rows, trows, grows);
out = struct('file', csvFile, 'points', numel(names), 'members', nMem, 'hoops', 2, 'tabs', numel(trows), 'links', numel(lrows), ...
    'gussets', numel(grows), 'maxTabFootDist_mm', maxFoot);

    function s = uOf(which)
        s = ''; if isempty(SR) || ~isfield(SR, 'static'), return, end
        k2 = isHoopE(:) & startsWith(F.lab(:), which); m = SR.static.member; u = SR.static.util;
        v = u(ismember(m, F.lab(k2))); if ~isempty(v), s = num(max(v)); end
    end
    function s = uMember(lab)
        s = ''; if isempty(SR) || ~isfield(SR, 'static'), return, end
        i = find(strcmp(SR.static.member, lab), 1); if ~isempty(i), s = num(SR.static.util(i)); end
    end
    function s = loadOf(key)
        s = ''; if isempty(SR) || ~isfield(SR, 'lugs'), return, end
        i = find(strcmp(SR.lugs.pickup, key), 1); if ~isempty(i), s = num(SR.lugs.F_N(i)); end
    end
    function s = memName(e)
        s = sprintf('%s-%s', fname(F.names{F.E(e, 1)}), fname(F.names{F.E(e, 2)}));
    end
end

function g = groupOf(n)
if endsWith(n, 'WC'), g = "WHEEL";
elseif endsWith(n, {'BJO', 'TRO', 'RTLO', 'PRO'}), g = "OUTBOARD";
elseif endsWith(n, {'BCP', 'BCPR', 'BCDA', 'DCP'}), g = "ACTUATION";
else, g = "PICKUP"; end
end

function s = nodeName(n, F)
n = char(n);
if endsWith(n, '_'), s = string(n(1:end-1)) + "_R";
elseif isfield(F, 'centre') && any(strcmp(F.centre, n)), s = string(n);
elseif ~any(strcmp(F.names, [n '_'])), s = string(n);           % no mirror: a centre node
else, s = string(n) + "_L"; end
end

function s = num(x)
if isempty(x) || ~isfinite(x), s = ''; else, s = sprintf('%.4g', x); end
end

function s = clean(x)
s = strrep(strrep(char(string(x)), ',', ';'), newline, ' ');
end
