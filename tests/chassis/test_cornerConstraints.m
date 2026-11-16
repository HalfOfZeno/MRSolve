function tests = test_cornerConstraints
%TEST_CORNERCONSTRAINTS The Step 7 constraint set from the frame stations (chassis/cornerConstraints.m, 16 Nov 2026).
% Gate "reproduce r77 / r78 first": on the MR002E stations the function returns the values the archived
% dev_mr002f_corner.m logged for the MR002F solves (reports/MR002F/act_front_r77v3.log, act_rear_r78v3.log), and the
% frozen MR002F corners (car/specs/MR002F.m hpFront_r77 / hpRear_r78) evaluate under it to the metrics and constraint
% values the solves saved (reports/MR002F/solve_front_car_r77_act75v3.mat, solve_rear_car_r78_act65v3.mat: d1, g1, da1).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
B = frameBaseMR002E(); B.usisTol = 3; B.t11half = 2;              % the 5 Nov tolerance settings the r77 / r78 solves ran with
S = frameStations(B, struct('lean', 8));     % r78 ran at 8.0 deg lean (the front does not use it)
root = suiteRoot(); rd = fullfile(root, 'reports', 'MR002F');
ht = struct('front', readmatrix(fullfile(rd, 'hosts_front_v3.csv')), 'rear', readmatrix(fullfile(rd, 'hosts_rear_v3.csv')));
% the r77 / r78 settings: front lower pickup anywhere in the base band, rear at the base node; front legs X -400..400;
% MH base +3.5 (the dev script's head-restraint room); the team wireframe host tubes (env MR002F_HOSTS)
[CC, info] = cornerConstraints(S, [], struct('lowBase', [false true], 'frontLegX', [-400 400], 'mhXShift', 3.5, 'hostTubes', ht, ...
    'usisTol', 3, 'keepOutClearance', 15, 'rearCage', false));   % the r77 / r78 solves' settings (before the 16 Nov ISO 13920
                                                                   % rework and the rear cage: RLFAI / RUFAI on the Main Hoop)
car = buildCar('MR002F'); f = fieldnames(CC);
for k = 1:numel(f), car.chassis.(f{k}) = CC.(f{k}); end
car.design.wheelRateTarget_Npmm = [35.62 42.07];                    % env MR002F_KW = ref (MR002E wheel rates)
tc.TestData = struct('S', S, 'CC', CC, 'info', info, 'car', car, 'rd', rd);
end

function testReproducesTheLoggedBoxes(tc)
CC = tc.TestData.CC; info = tc.TestData.info;
verifyEqual(tc, round(CC.cornerBoxFront_mm.tie_inner, 1), [-405.7 125 297.8; -283.2 230 436.6], 'AbsTol', 1e-9);
verifyEqual(tc, round(CC.cornerBoxRear_mm.tie_inner, 1), [1267.8 214.3 78.7; 1694.6 345.5 351.1], 'AbsTol', 1e-9);
verifyEqual(tc, info.usis, [351.1 399.7], 'AbsTol', 1e-9);
verifyEqual(tc, info.baseFront, [82.7 200], 'AbsTol', 1e-9);
verifyEqual(tc, info.baseRear, [80.7 84.7], 'AbsTol', 1e-9);
verifyEqual(tc, info.bulkheadX, -444.6, 'AbsTol', 0.05);
verifyEqual(tc, round(info.pedal), [-407 -37; -140 140; 140 390]);
end

function testFrontR77ReproducesTheSavedSolve(tc)
reproduce(tc, 'front', 'solve_front_car_r77_act75v3.mat');
end

function testRearR78ReproducesTheSavedSolve(tc)
reproduce(tc, 'rear', 'solve_rear_car_r78_act65v3.mat');
end

function testStationsMoveTheBoxes(tc)
% the boxes follow the stations: the Front Hoop plane, the Main Hoop plane (MR002F rule) and the rear post
B = frameBaseMR002E(); v = struct('dxD', -100, 'dFH', -50, 'dMH', 30, 'lean', 9, 'L', 1550);
S = frameStations(B, v); CC = cornerConstraints(S, [], struct('rearCage', false));
verifyEqual(tc, mean(CC.cornerBoxFront_mm.upper_mr(:, 1)), S.fh.x, 'AbsTol', 1e-9);
verifyEqual(tc, mean(CC.cornerBoxRear_mm.lower_mf(:, 3)), S.mh.baseZ, 'AbsTol', 1e-9);   % lowBase default: at the node
verifyEqual(tc, mean(CC.cornerBoxRear_mm.upper_mr(:, 1)), S.post.x, 'AbsTol', 1e-9);
verifyEqual(tc, CC.hoopCouplingRear.lean, 9);
end

function testRearCageFreesTheFrontPickupsOfTheMainHoop(tc)
% user, 16 Nov 2026: "Do not constrain RU/RL FAI on the main hoop ... It can form its own rear cage with the diff inside"
B = frameBaseMR002E(); v = struct('dxD', -100, 'dFH', -50, 'dMH', 30, 'lean', 9, 'L', 1550);
S = frameStations(B, v); [CC, info] = cornerConstraints(S, []); r = S.tubeR;
tc.verifyTrue(info.rearCage, 'the rear cage is the default');
for f = {'upper_mf', 'lower_mf'}
    bx = CC.cornerBoxRear_mm.(f{1});
    tc.verifyEqual(bx(:, 1)', [S.mh.x + 2 * r, S.post.x - 120], 'AbsTol', 1e-9, 'X: anywhere between the MH and the post');
    tc.verifyGreaterThanOrEqual(bx(1, 2), S.post.y + r + 17.1 - 1e-9, 'on the cage rails at the post Y (tab window)');
end
tc.verifyEqual(CC.hoopCouplingRear.lean, 0, 'the cage front plane is vertical');
tc.verifyEqual(CC.toeLinkPostRear.y0, S.post.y); tc.verifyEqual(CC.toeLinkPostRear.y1, S.post.y);
% the stations: the solved RUFAI / RLFAI set the cage front plane, never the Main Hoop
cR = struct('upper', struct('mf', [1600 280 330], 'mr', [S.post.x 280 330]), 'lower', struct('mf', [1601 280 120], 'mr', [S.post.x 280 120]));
cF = struct('upper', struct('mr', [S.fh.x 250 380]), 'lower', struct('mr', [S.fh.x 250 90]));
[v2, si] = stationsFromPickups(cF, cR, S, B);
tc.verifyEqual(v2.dMH, S.v.dMH, 'the Main Hoop stays at the Step 6 pick');
tc.verifyEqual(si.cageFrontX, 1600.5, 'AbsTol', 1e-9); tc.verifyEqual(si.cageLength_mm, S.post.x - 1600.5, 'AbsTol', 1e-9);
end

% ------------------------------------------------------------------------------------------------- helpers
function reproduce(tc, axle, file)
car = tc.TestData.car; L = load(fullfile(tc.TestData.rd, file), 'd1', 'g1', 'da1');
rp = rankedParams(car, axle);
if strcmp(axle, 'front'), hp = car.geometry.hpFront; else, hp = car.geometry.hpRear; end
c = hpToCorner(hp, rp, axle); [d, g] = evaluateCornerR(c, rp);
verifyLessThanOrEqual(tc, max(g), 1e-5, sprintf('%s: gMax %.3g (row %d)', axle, max(g), find(g == max(g), 1)));
verifyEqual(tc, numel(g), numel(L.g1), sprintf('%s: number of constraint rows', axle));
fn = fieldnames(L.d1);
for k = 1:numel(fn)
    a = L.d1.(fn{k});
    if isnumeric(a) && isscalar(a) && isfinite(a) && isfield(d, fn{k})
        verifyEqual(tc, d.(fn{k}), a, 'AbsTol', 1e-6 * max(1, abs(a)), sprintf('%s %s', axle, fn{k}));
    end
end
if isfield(c, 'rocker') && isstruct(L.da1) && isfield(L.da1, 'motionRatio')
    da = evaluateActuationR(c, rp);
    verifyEqual(tc, da.motionRatio, L.da1.motionRatio, 'AbsTol', 1e-6, sprintf('%s motion ratio', axle));
    verifyEqual(tc, da.progression, L.da1.progression, 'AbsTol', 1e-6, sprintf('%s progression', axle));
end
end
