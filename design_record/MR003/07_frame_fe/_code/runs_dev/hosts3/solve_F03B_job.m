% explore: actuation stage only on the F03A / R03A seed corners (scouting the host-node packaging; not a solve of record)
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
addpath(fullfile(root, 'runs', '_dev', 'tube125'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts2'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts3'), '-begin');
LAYOUT_RUN = getenv('MRSOLVE_S7_LAYOUT'); if isempty(LAYOUT_RUN), LAYOUT_RUN = '20261116T223158_9ca398'; end   % L04B
J = jsondecode(fileread(fullfile(root, 'runs', LAYOUT_RUN, 'run.json'))); st = J.stages; if iscell(st), st = [st{:}]; end
k = find(strcmp({st.name}, 'layoutMass'), 1); Lq = load(fullfile(root, st(k).outputsPath)); S = Lq.out.S;
[hmF, hmR, hsw] = mr003HostModel(S);
hmR.hosts.damper = {'CU', 'CT', 'PH', 'PB0', 'PB'};   % CU / CT alone cannot host a 200 mm TTX25 with the rocker on PM (header)
tb = [S.post.x - 2 - 25.4 - 2, S.post.y - 2, 75 - 27.4; S.post.x + 2 + 14, S.post.y + 15.875 + 23, 420 + 27.4];   % PB node region
cc = struct('rack', 'between', 'rackY', [143.78 145.78], 'lowBase', [false true], 'baseBand', [80 230], ...
    'actuationExtra', struct('front', struct('hostModel', hmF), 'rear', struct('hostModel', hmR, 'halfShaftWindow', hsw)), ...
    'tieInnerBoxRear', tb, 'toeLinkPostOff', true);
hmR.mirrorDamper = true;
w = 100 + 15.875 + 23;                                               % lever cap + upsized radius + tab hi
cfx = [S.mh.x + 2 * S.tubeR, S.post.x - 120]; pbx = S.post.x + 2;   % cage front-plane box X, post box X (cornerConstraints)
zCT = 800; zLo = 75;                                                 % CT ~797.5 (brace rule), lowest host Z: pickup band 75 / PB0 108.6
abox = [max(cfx(1) - w, S.mh.x + S.tubeR + 17), pbx + w; S.post.y - w, S.post.y + w; max(zLo - w, 25), zCT + w];
[Kc, ~] = mr003KeepOuts(S, struct('xMin', abox(1, 1), 'voxel', 4)); infl = 17 + 25 + 20;
for jk = 1:numel(Kc), P = Kc(jk).P; kk = all(P >= abox(:, 1).' - infl & P <= abox(:, 2).' + infl, 2); Kc(jk).P = P(kk, :); end
cc.rearFrontPlane = false; cc.actuationBoxRear = abox; cc.keepOutBoxesRear = {[1461 1848; -725 725; 730 871]};
cc.actuationExtra.rear = struct('hostModel', hmR, 'halfShaftWindow', hsw, 'keepOutClouds', Kc);
Z = load(fullfile(root, 'runs', '_dev', 'hosts', 'seeds_F03A_R03A.mat'), 'hpSeedF', 'hpSeedR');
cs = {'geometry.rimInnerRadius_m', 0.159; 'geometry.uprightAxialMin_mm', 65.6; 'geometry.uprightRadiusMin_mm', 60; ...
      'design.wheelRateTarget_Npmm', [35.46 41.90]; 'steering.rackTravel_mm', 67.68; 'steering.rackMmPerTurn', 101.65; ...
      'steering.tieRodAngleMax_deg', 9.5; 'steering.rackModel', 'NARRco Mk II 11.4 T15'; ...
      'geometry.hpFront', Z.hpSeedF; 'geometry.hpRear', Z.hpSeedR};
% solve F03B (17 Nov 2026): F03A's front kinematics held, the actuation re-solved with rule B (rocker clevis = one
% bracket, foot within 1 OD of PU) - user decision 17 Nov. Damper eyes on BX (D16). Shadow runs/_dev/hosts3.
AX = 'front'; ZF = load(fullfile(root, 'runs', '_dev', 'hosts3', 'hp_F03A.mat')); cs(strcmp(cs(:, 1), 'geometry.hpFront'), 2) = {ZF.hpF03A};
car = Lq.out.optimize.car; for kk = 1:size(cs, 1), car = setNested(car, cs{kk, 1}, cs{kk, 2}); end
[CC, ~] = cornerConstraintsWindow(S, Lq.out.optimize.window, car, cc); fn = fieldnames(CC); for kk = 1:numel(fn), car.chassis.(fn{kk}) = CC.(fn{kk}); end
try
    T = rankedTargets(car, fullfile(root, 'reports', 'ranking', 'ranking_v2c.mat'));
    [hp, RR] = optimizeCornerRanked(car, AX, struct('seed', 'car', 'stages', 'actuation', 'nStarts', 12, 'targets', T, 'rng', 0));
    rp = rankedParams(car, AX); c = hpToCorner(hp, rp, AX); [da, ga] = evaluateActuationR(c, rp);
    save(fullfile(root, 'runs', '_dev', 'hosts', 'solve_F03B.mat'), 'hp', 'RR', 'da', 'ga');
catch e
    fid = fopen(fullfile(root, 'runs', '_dev', 'hosts', 'solve_F03B_err.txt'), 'w'); fprintf(fid, '%s', getReport(e, 'extended', 'hyperlinks', 'off')); fclose(fid);
end

