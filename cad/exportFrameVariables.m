function out = exportFrameVariables(car, S, B, file, opts)
%EXPORTFRAMEVARIABLES The one SolidWorks variable file for a frame iteration
% (2 Nov 2026, MR003): every hardpoint and frame station the MR00x macros
% read, in the MR002E naming ("NAME" = value, mm), so MR002_build_car_D.bas
% builds the new car unchanged (Tools > Equations > Link to external file).
%   out = exportFrameVariables(car, S, B, file)
%   car   designed car (hpFront / hpRear, left corners); S frameStations; B base layout
%   opts.prefix   name of the iteration for the header (default car.meta.name)
%   out.vars      cell {name, value}; out.tabs table (pickup, foot, tab length, pass)
% Tab feet (<hp>_TFX/Y/Z): the point on the tube centre line the tab leaves
% from - the hoop / rail / post at the pickup's X and Z with the tube's Y -
% so (hardpoint - foot) - tube radius is the tab length the CAD sees.
if nargin < 5 || isempty(opts), opts = struct(); end
hf = car.geometry.hpFront; hr = car.geometry.hpRear; v = {}; d = S.v.dxD;
add = @(n, x) [v; {n, x}];
P = @(pre, p) {[pre '_X'], p(1); [pre '_Y'], p(2); [pre '_Z'], p(3)};
corner = {'F', hf, 'TRO', 'TRI', 'TRAX'; 'R', hr, 'RTLO', 'RTLI', 'RTLAX'};
for k = 1:2
    c = corner{k, 1}; hp = corner{k, 2};
    v = [v; P([c 'LBJO'], hp.lower.ballJoint0); P([c 'LFAI'], hp.lower.legPoints(1, :)); P([c 'LRAI'], hp.lower.legPoints(2, :)); ...
        P([c 'UBJO'], hp.upper.ballJoint0); P([c 'UFAI'], hp.upper.legPoints(1, :)); P([c 'URAI'], hp.upper.legPoints(2, :)); ...
        P(corner{k, 3}, hp.tie.outer0); P(corner{k, 4}, hp.tie.inner0); P(corner{k, 5}, getfield_or(hp.tie, 'rackAxisDir', [0 1 0])); ...
        P([c 'WC'], hp.wheel.center0); P([c 'PRO'], hp.pushrod.inboardOnArm); P([c 'BCP'], hp.bellcrank.pivot); ...
        P([c 'BCAX'], hp.bellcrank.axisDir); P([c 'BCPR'], hp.bellcrank.pushrodArmPoint0); P([c 'BCDA'], hp.bellcrank.damperArmPoint0); ...
        P([c 'DCP'], hp.damper.chassisPoint); P([c 'RP1'], hp.bellcrank.pivot - 20 * hp.bellcrank.axisDir); ...
        P([c 'RP2'], hp.bellcrank.pivot + 20 * hp.bellcrank.axisDir)]; %#ok<AGROW>
end
if isfield(hr, 'driveshaft'), v = [v; P('RDSI', hr.driveshaft.inboardPoint)]; end
% --- frame stations ---------------------------------------------------------
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
uf = hf.upper.legPoints(2, 3); ur = hr.upper.legPoints(1, 3); f7 = hf.lower.legPoints(2, 3);
v = [v; {'BH_X', S.bh.x; 'BH_Y', S.bh.y; 'BH_Z0', S.bh.z0; 'BH_Z1', S.bh.z1; ...
    'FH_X', S.fh.x; 'FH_Y', S.fh.y; 'FH_BASE_Z', S.fh.baseZ; 'FH_ZTOP', S.fh.topZ; 'FH_R', S.fh.r; 'FHB_Z', S.fh.braceZ; ...
    'MH_X', S.mh.x; 'MH_Y', S.mh.y; 'MH_BASE_Z', S.mh.baseZ; 'MH_ZTAPER', S.mh.zTaper; 'MH_YBEND', S.mh.yBend; 'MH_ZBEND', S.mh.zBend; ...
    'MH_R', S.mh.r; 'MH_BRACE_Z', S.mh.braceZ; 'MH_LEAN', S.mh.lean; ...
    'POST_X', S.post.x; 'POST_Y', S.post.y; 'POST_ZTOP', S.post.zTop; 'SIS_LO_Z', S.sisLoZ; 'USIS_MIN_Z', S.sisLoZ - S.tubeR + 290; ...
    'USIS_F_Z', uf; 'FUP_Z', 412; 'TUBE_OD', 2 * S.tubeR; 'STRUT_X', 699.5 + d; 'FLOOR_X1', 800 + d; 'FLOOR_X2', 960 + d; ...
    'RACK_LAT_X', hf.tie.inner0(1) - 35; 'RACK_LAT_Z', hf.tie.inner0(3); 'LPSTRUT_X', (mhx(82.7) + S.post.x) / 2}];
% engine, sprocket, diff (MR002E mounts moved with the engine block)
de = S.engine.com(1) - B.engine.com(1);
eng = {'ENG_A', [1269.3 185.7 374]; 'ENG_B', [1276.6 -176.3 380.5]; 'ENG_C', [1595.5 -75.8 513.1]; 'ENG_D', [1595.5 73.2 513.1]};
for k = 1:4, v = [v; P(eng{k, 1}, eng{k, 2} + [de 0 0])]; end %#ok<AGROW>
v = [v; {'ENG_LAT_F_Z', 340; 'ENG_LAT_R_Z', 513; 'ENG_C_TY', -230; 'ENG_D_TY', 227; ...
    'SPR_X', S.engine.spr(1); 'SPR_Y', S.engine.spr(2); 'SPR_Z', S.engine.spr(3); ...
    'ENG_CG_X', S.engine.com(1); 'ENG_CG_Y', S.engine.com(2); 'ENG_CG_Z', S.engine.com(3); ...   % 4 Nov 2026: engine mass at its CG (frame FE)
    'ENGBOX_X0', S.engine.box(1, 1); 'ENGBOX_X1', S.engine.box(1, 2); 'ENGBOX_Y', S.engine.box(2, 2); 'ENGBOX_Z0', S.engine.box(3, 1); 'ENGBOX_Z1', S.engine.box(3, 2); ...
    'DIFF_X', S.diff.x; 'DIFF_Y', S.diff.y; 'DIFF_Z', S.diff.z; 'DIFF_HALF', S.diff.half; 'FLANGE_DY', -141.4}];
% driver reference (Percy, translated with the cockpit) and the steering wheel
dr = S.driver;
padT = 40; if strcmpi(getfield_or(getfield_or(car, 'rules', struct()), 'ruleset', 'FS2027'), 'FSAE2027'), padT = 38; end   % FS T 5.7.2 pad >= 40 mm (FSAE T.2.8.7.b 38)
v = [v; {'DRV_HIP_X', dr.hip(1); 'DRV_HIP_Z', dr.hip(2); 'DRV_SH_X', dr.sh(1); 'DRV_SH_Z', dr.sh(2); 'DRV_HEAD_X', dr.head(1); 'DRV_HEAD_Z', dr.head(2); ...
    'DRV_HEADR', dr.headR; 'DRV_KNEE_X', dr.knee(1); 'DRV_KNEE_Z', dr.knee(2); 'DRV_FOOT_X', dr.foot(1); 'DRV_FOOT_Z', dr.foot(2); ...
    'DRV_TOE_X', dr.toe(1); 'DRV_TOE_Z', dr.toe(2); 'SW_TOP_X', S.sw.top(1); 'SW_TOP_Z', S.sw.top(2); 'SW_BOT_X', S.sw.bot(1); 'SW_BOT_Z', S.sw.bot(2); ...
    'PAD_S0', 685; 'PAD_S1', 975; 'PAD_W', 180; 'PAD_T', padT; 'HR_Z1', 830; 'HR_Z2', 1020}];
% switches (as MR002E rev D)
% front rocker lateral: lower FBHS (MR002E macro) or upper FBHS (v3, car.chassis.actuationPointZFront_mm.pivotLine)
apz = getfield_or(car.chassis, 'actuationPointZFront_mm', []); rkUp = isstruct(apz) && isfield(apz, 'pivotLine') && apz.pivotLine(2) == S.bh.z1;
v = [v; {'OPT_MIRROR', 1; 'OPT_FRONT_ROCKER_LAT', 1; 'OPT_ENGINE_BOX', 1; 'OPT_DIAG_TOP', 1; 'OPT_LOWPICK', 1; 'OPT_LPSTRUT', 0; ...
    'OPT_TABS', 1; 'OPT_STRUT', 0; 'OPT_FURAI_LAT', 0; 'OPT_FH_UF', 0; 'OPT_HR', 1; 'OPT_FRONT_ROCKER_UP', double(rkUp)}];
if isfield(S, 'pedalEnv'), e = S.pedalEnv; v = [v; {'PEDAL_X0', e(1,1); 'PEDAL_X1', e(1,2); 'PEDAL_Y', e(2,2); 'PEDAL_Z0', e(3,1); 'PEDAL_Z1', e(3,2)}]; end
% MR004 (car/carMR004.m): rear damper bridge at the rear damper eyes' X; diff-carrier loads into the rear-post nodes
apzR = getfield_or(car.chassis, 'actuationPointZRear_mm', []); rearOnTubes = isstruct(apzR) && isfield(apzR, 'pivotLine');
if isfield(car.chassis, 'rearDamperBridge_mm'), v = [v; {'OPT_REAR_DAMPER_BRIDGE', 1; 'RDB_X', hr.damper.chassisPoint(1)}]; end
if getfield_or(car.chassis, 'diffMountToNodes', false), v = [v; {'OPT_DIFF_NODES', 1}]; end
if getfield_or(car.chassis, 'postsToUpperRail', false), v = [v; {'OPT_POST_TO_UPPER', 1}]; end
if getfield_or(car.chassis, 'pedalTray', false), v = [v; {'OPT_PEDAL_TRAY', 1}]; end
% --- tab feet ---------------------------------------------------------------
r = S.tubeR;
zLoFBHS = @(x) S.bh.z0 + (S.fh.baseZ - S.bh.z0) * (x - S.bh.x) / (S.fh.x - S.bh.x);
zUpFBHS = @(x) S.bh.z1 + (412 - S.bh.z1) * (x - S.bh.x) / (S.fh.x - S.bh.x);
% front rocker lateral: lower FBHS (MR002E macro) or upper FBHS (v3, car.chassis.actuationPointZFront_mm.pivotLine)
if rkUp, zRk = zUpFBHS; rkName = 'upper FBHS (rocker)'; else, zRk = zLoFBHS; rkName = 'lower FBHS (rocker)'; end
yRail = @(x) S.bh.y + (S.fh.y - S.bh.y) * (x - S.bh.x) / (S.fh.x - S.bh.x);
% rear upper rail (M8 = Main Hoop at the RUFAI node -> PT = post top), for the MR004 rear rocker pivot
xM8 = mhx(ur); yRR = @(x) S.mh.y + (S.post.y - S.mh.y) * (x - xM8) / (S.post.x - xM8); zRR = @(x) ur + (S.post.zTop - ur) * (x - xM8) / (S.post.x - xM8);
tabs = {
 'FLFAI', hf.lower.legPoints(1, :), @(p) [p(1) yRail(p(1)) p(3)], 'FBHS post'
 'FUFAI', hf.upper.legPoints(1, :), @(p) [p(1) yRail(p(1)) p(3)], 'FBHS post'
 'FLRAI', hf.lower.legPoints(2, :), @(p) [S.fh.x S.fh.y p(3)], 'Front Hoop base'
 'FURAI', hf.upper.legPoints(2, :), @(p) [S.fh.x S.fh.y p(3)], 'Front Hoop at USIS'
 'RLFAI', hr.lower.legPoints(1, :), @(p) [mhx(p(3)) S.mh.y p(3)], 'Main Hoop base'
 'RUFAI', hr.upper.legPoints(1, :), @(p) [mhx(p(3)) S.mh.y p(3)], 'Main Hoop at USIS'
 'RLRAI', hr.lower.legPoints(2, :), @(p) [S.post.x S.post.y p(3)], 'rear post'
 'RURAI', hr.upper.legPoints(2, :), @(p) [S.post.x S.post.y p(3)], 'rear post'
 'RTLI',  hr.tie.inner0,            @(p) [p(1) S.mh.y p(3)], 'toe-link post'
 'TRI',   hf.tie.inner0,            @(p) [p(1) - 35 p(2) p(3)], 'rack lateral'
 'FBCP',  hf.bellcrank.pivot,       @(p) [p(1) p(2) zRk(p(1))], rkName
 'FDCP',  hf.damper.chassisPoint,   @(p) [p(1) p(2) zUpFBHS(p(1))], 'upper FBHS (damper)'};
if rearOnTubes
    tabs = [tabs; {'RBCP', hr.bellcrank.pivot, @(p) [p(1) yRR(p(1)) zRR(p(1))], 'rear upper rail (rocker)'}];
    if isfield(car.chassis, 'rearDamperBridge_mm')
        tabs = [tabs; {'RDCP', hr.damper.chassisPoint, @(p) [p(1) p(2) 513], 'rear damper bridge'}];
    else
        tabs = [tabs; {'RDCP', hr.damper.chassisPoint, @(p) [p(1) yRR(p(1)) zRR(p(1))], 'rear upper rail (damper)'}];
    end
end
nT = size(tabs, 1); L = nan(nT, 1); feet = nan(nT, 3); ok = true(nT, 1); onY = true(nT, 1);
for k = 1:nT
    p = tabs{k, 2}; f = tabs{k, 3}(p); feet(k, :) = f; L(k) = norm(p - f) - r;
    onY(k) = ~any(strcmp(tabs{k, 1}, {'TRI', 'FBCP', 'FDCP', 'RBCP', 'RDCP'}));
    tr = buildTolerance().tab; ok(k) = ~onY(k) || (L(k) >= tr(1) - 1e-6 && L(k) <= tr(2) + 1e-6);
    v = [v; {[tabs{k, 1} '_TFX'], f(1); [tabs{k, 1} '_TFY'], f(2); [tabs{k, 1} '_TFZ'], f(3)}]; %#ok<AGROW>
end
out.tabs = table(tabs(:, 1), tabs(:, 4), feet, cell2mat(tabs(:, 2)), L, ok, 'VariableNames', {'pickup', 'tube', 'foot', 'hardpoint', 'tab_mm', 'pass_8_25'});
out.vars = v;
fid = fopen(file, 'w');
for k = 1:size(v, 1), fprintf(fid, '"%s" = %.4f\n', v{k, 1}, v{k, 2}); end
fclose(fid);
out.file = file; out.n = size(v, 1);
end
