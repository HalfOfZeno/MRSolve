function [hmF, hmR, hsw, info] = mr003HostModel(S)
%MR003HOSTMODEL Host-node models (hostNodeModel data) for the MR003 F03A / R03A corner solves (17 Nov 2026; shadow).
% Topology = frame r3 recommended (Handoffs MR003 SSOT section 6 / MR003/frame/MR003_frame_r3_status.md section 3: CT
% brace foot, front bay D19, pool floorX + cageC + bhDiag + topX + floorXbb, diff laterals option a) + the rear-left
% engine-boss tube CU-EC (r3 section 6 proposal). Node rules from runs/_dev/frame/bfeModelR3.m, except the front pickup
% posts: post axis = pickup - (rC + 17.1) y (bfeModelR3 uses tabMin 15, below the team tab window 17.1-23: with 17.1 the
% FUFAI / FLFAI tabs are legal on an N post and on its C upsize). S = frameStations of the stations (L04B).
in = 25.4; rA = 1.25 * in / 2; rC = in / 2; rN = 0.75 * in / 2;
rr = struct('A', [rA rA], 'B', [rA rA], 'C', [rC rA], 'N', [rN rC]);   % [now, after the largest upsize in the family]
py = S.post.y; tab = [17.1 23]; so = rC + tab(1);
ns = struct('name', {}, 'type', {}, 'src', {}, 'a', {}, 'b', {}, 'v', {});
add = @(ns, name, type, src, a, b, v) [ns, struct('name', name, 'type', type, 'src', src, 'a', a, 'b', b, 'v', v)];
% ---- rear --------------------------------------------------------------------------------------------------------
R = ns;
R = add(R, 'CL', 'plane', 'lower.mf', '', '', py); R = add(R, 'CU', 'plane', 'upper.mf', '', '', py);
R = add(R, 'PB', 'plane', 'lower.mr', '', '', py); R = add(R, 'PM', 'plane', 'upper.mr', '', '', py);
R = add(R, 'PT', 'fixed', '', '', '', [S.post.x py S.post.zTop]);
zH = S.harness(2); yLeg = @(z) S.mh.y + (z > S.mh.zTaper) .* (min(z, S.mh.zBend) - S.mh.zTaper) * (S.mh.yBend - S.mh.y) / (S.mh.zBend - S.mh.zTaper);
mhX = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
M1 = [mhX(S.fh.baseZ) S.mh.y S.fh.baseZ]; M8 = [mhX(S.usisZ) yLeg(S.usisZ) S.usisZ]; MB = [mhX(S.mh.braceZ) yLeg(S.mh.braceZ) S.mh.braceZ];
ld = [mhX(S.mh.zTaper) S.mh.y S.mh.zTaper] - MB; ld = ld / norm(ld);
R = add(R, 'M1', 'fixed', '', '', '', M1); R = add(R, 'M8', 'fixed', '', '', '', M8); R = add(R, 'MB', 'fixed', '', '', '', MB);
R = add(R, 'CT', 'ct', '', 'CU', '', [MB ld 30.5 py]);
Rc = S.chain.odR / 2 + 8 + rN + 17; xs = S.diff.x; zs = S.diff.z;
R = add(R, 'PB0', 'band', '', 'PB', '', [xs zs Rc -1 NaN]); R = add(R, 'PH', 'band', '', 'PM', '', [xs zs Rc 1 S.post.zTop - 30]);
R = add(R, 'PB0_', 'mir', '', 'PB0', '', []); R = add(R, 'PH_', 'mir', '', 'PH', '', []);
R = add(R, 'DLa', 'yset', '', 'PB0', '', 64); R = add(R, 'DLb', 'yset', '', 'PB0', '', -116);
R = add(R, 'DHa', 'yset', '', 'PH', '', 64); R = add(R, 'DHb', 'yset', '', 'PH', '', -116);
G = bosses(S); R = add(R, 'EC', 'fixed', '', '', '', G(3, :));
tl = {'CL','CU','C'; 'CT','CU','C'; 'CU','PM','C'; 'CL','PB','C'; 'PB','PM','N'; 'PB0','PB','N'; 'PM','PH','N'; 'PH','PT','N';
      'PB0','DLa','N'; 'DLa','DLb','N'; 'DLb','PB0_','N'; 'PH','DHa','N'; 'DHa','DHb','N'; 'DHb','PH_','N';
      'DLa','DHa','C'; 'DLb','DHb','C'; 'M8','CU','C'; 'M1','CU','C'; 'M1','CL','C'; 'CT','M8','C'; 'MB','CT','B'; 'CU','EC','C'};
hmR = struct('nodes', R, 'tubes', tubes(tl, rr), 'hosts', struct('pivot', {{'PM'}}, 'damper', {{'CU', 'CT'}}, 'toe', {{'PB'}}), ...
    'share', struct('node', {'PM', 'CU', 'PB', 'CL'}, 'src', {'upper.mr', 'upper.mf', 'lower.mr', 'lower.mf'}), ...
    'tab', tab, 'axTol', buildTolerance().pickup, 'sepMin', 2 * 1.5 * 8 + 2 * buildTolerance().pickup, 'mirrorDamper', false);
% ---- front -------------------------------------------------------------------------------------------------------
F = ns; fx = S.fh.x; fy = S.fh.y; by = 184.1;
F = add(F, 'BB', 'fixed', '', '', '', [S.bh.x by S.bh.z0]); F = add(F, 'BT', 'fixed', '', '', '', [S.bh.x by S.bh.z1]);
F = add(F, 'F1', 'fixed', '', '', '', [fx fy S.fh.baseZ]); F = add(F, 'F8', 'fixed', '', '', '', [fx fy S.usisZ]);
F = add(F, 'FB', 'fixed', '', '', '', [fx fy S.fh.braceZ]); F = add(F, 'F7', 'zfrom', 'lower.mr', '', '', [fx fy]);
F = add(F, 'PL', 'dy', 'lower.mf', '', '', so); F = add(F, 'PU', 'dy', 'upper.mf', '', '', so);
F = add(F, 'BX', 'xc', '', 'BT', 'PU', []); F = add(F, 'PX', 'xc', '', 'PL', 'F1', []); F = add(F, 'BF', 'xc', '', 'BB', 'F1', []);
for nm = {'BB', 'BT', 'F1', 'PL', 'PU'}, F = add(F, [nm{1} '_'], 'mir', '', nm{1}, '', []); end
tf = {'BB','BT','B'; 'BB','BB_','B'; 'BT','BT_','B'; 'BT','FB','B'; 'BB','PL','C'; 'PL','F1','C'; 'BT','F8','C'; 'BT','PL','C';
      'PL','F8','C'; 'PL','PU','N'; 'PU','F8','N'; 'PL','F7','N'; 'PL','PX','N'; 'PX','F1_','N'; 'PL_','PX','N'; 'PX','F1','N';
      'BB','BT_','C'; 'BT','BX','N'; 'BX','PU_','N'; 'BT_','BX','N'; 'BX','PU','N'; 'BB','BF','N'; 'BF','F1_','N'; 'BB_','BF','N'; 'BF','F1','N';
      'F1','F7','A'; 'F7','F8','A'; 'F8','FB','A'};
hmF = struct('nodes', F, 'tubes', tubes(tf, rr), 'hosts', struct('pivot', {{'PU'}}, 'damper', {{'BX'}}), ...
    'share', struct('node', {'PU', 'PL'}, 'src', {'upper.mf', 'lower.mf'}), ...
    'tab', tab, 'axTol', buildTolerance().pickup, 'sepMin', hmR.sepMin, 'mirrorDamper', true);
% ---- half-shaft window (rear) ------------------------------------------------------------------------------------
yc = [124 166] + 25;   % DVT-DIFF-A-1 output flanges at car Y +124 / -166 (SSOT section 5) + 25 mm to the CV centre (r3Inputs)
hsw = struct('pIn', [S.diff.x yc(1) S.diff.z; S.diff.x yc(2) S.diff.z], 'bootR', 45, 'bootL', 80, 'shaftR', 15, ...
    'clear', 15 + buildTolerance().part, 'tubes', {{'CL', 'PB'; 'CU', 'PM'; 'CL', 'CU'; 'PB', 'PM'; 'PB0', 'PB'; 'PM', 'PH'}});
info = struct('tubeRadii', rr, 'frontPostOffset', so, 'sepMin', hmR.sepMin);
end

function T = tubes(tl, rr)
T = struct('a', tl(:, 1).', 'b', tl(:, 2).', 'rLo', 0, 'rHi', 0);
for k = 1:size(tl, 1), q = rr.(tl{k, 3}); T(k).rLo = q(1); T(k).rHi = q(2); end
end

function G = bosses(S)
% engine bosses at the pose (runs/_dev/frame/r3Final bossesOf: CBR600RR STEP boss centres, engine frame -> car)
B0 = [529.46 539.3 -51; 891.46 546.6 -44.5; 790.96 865.5 88.1; 641.96 865.5 88.1];
G = [B0(:, 2) + 730.0 + S.engineShift, -(715.16 - B0(:, 1)), B0(:, 3) + 425.0]; ep = S.enginePose; pv = ep.pivot_xz;
c = cosd(ep.th_deg); s = sind(ep.th_deg); dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2);
G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
end
