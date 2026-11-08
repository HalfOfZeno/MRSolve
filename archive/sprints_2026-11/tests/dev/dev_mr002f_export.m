% dev_mr002f_export (5 Nov 2026, MR002F): (1) upright / rocker / damper design LOADS for the CAD FEA / generative study,
% (2) the geometry JSON the STEP assembly generator reads (frame members, hardpoints, wheels, engine / diff / chain, AIP / IA).
% Loads: the suite's load cases (structure/loadCases: lap-sim peak lateral, braking, traction, combined friction ellipse,
% 3 g one-wheel bump, 3 g + 2 g kerb), each wheel at its loaded travel, through cornerMemberForces (upright statics:
% upper legs + tie rod two-force members, lower ball joint 3-D, pushrod on the lower arm; rocker: damper from the moment about
% the rocker axis). Right wheels are mirrored onto the left corner model (as frameLoadCasesFE). Loads are ON THE UPRIGHT /
% ON THE ROCKER in the car frame (X rearward, Y left, Z up), N; points in mm.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); od = fullfile(root, 'reports', 'MR002F', 'CAD');
PK = load(fullfile(od, 'MR002F_package.mat')); car = carDerive(PK.car); V = PK.V;
LCs = loadCases(car); [hpF, hpR] = carHardpoints(car);
cor = struct('F', struct('hp', hpF, 'd', deriveCornerGeometry(hpF), 'sweep', car.derived.sweepFront, 'rate', car.derived.wheelRateFront_Npmm), ...
             'R', struct('hp', hpR, 'd', deriveCornerGeometry(hpR), 'sweep', car.derived.sweepRear, 'rate', car.derived.wheelRateRear_Npmm));
sFz = LCs(1).staticFz; if numel(sFz) == 2, sFz = [sFz(1) sFz(1) sFz(2) sFz(2)]; end
rows = {}; W = {'FL', 'FR', 'RL', 'RR'};
for c = 1:numel(LCs)
    L = LCs(c);
    for w = 1:4
        k = W{w}; ax = k(1); right = k(2) == 'R';
        if strcmp(L.kind, 'design'), if w ~= 1 && w ~= 3, continue, end, f = L.corners.([ax 'L']); else, f = L.corners.(k); end
        if right, f = f .* [1 -1 1]; end
        C = cor.(ax); ok = C.sweep.converged & isfinite(C.sweep.wheelTravel);
        tr = min(max((f(3) - sFz(w)) / max(C.rate, 1e-6), min(C.sweep.wheelTravel(ok))), max(C.sweep.wheelTravel(ok)));
        th = interp1(C.sweep.wheelTravel(ok), C.sweep.thetaL(ok), tr, 'linear', 'extrap');
        [pose, fl] = solveCornerPose(C.hp, C.d, th, 0); if ~fl.converged, pose = solveCornerPose(C.hp, C.d, 0, 0); end
        F = cornerMemberForces(C.hp, C.d, pose, f, struct('FxAtWheelCentre', L.FxAtWheelCentre && ax == 'R'));
        b = F.ballJoints; p = F.pivots; m = F.members;
        rows(end + 1, :) = {L.name, k, round(tr, 1), f(1), f(2), f(3), b.upper(1), b.upper(2), b.upper(3), b.upper_N, b.lower(1), b.lower(2), b.lower(3), b.lower_N, ...
            b.tieRodOuter(1), b.tieRodOuter(2), b.tieRodOuter(3), b.tieRodOuter_N, m.pushrod, m.damper, p.rockerPivot(1), p.rockerPivot(2), p.rockerPivot(3), norm(p.rockerPivot), ...
            p.damperChassis(1), p.damperChassis(2), p.damperChassis(3), m.upperFront, m.upperRear, m.lowerFront, m.lowerRear, m.tieRod}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'case', 'wheel', 'travel_mm', 'tyreFx', 'tyreFy', 'tyreFz', 'UBJx', 'UBJy', 'UBJz', 'UBJ_N', 'LBJx', 'LBJy', 'LBJz', 'LBJ_N', ...
    'TROx', 'TROy', 'TROz', 'TRO_N', 'pushrod_N', 'damper_N', 'rockerPivotX', 'rockerPivotY', 'rockerPivotZ', 'rockerPivot_N', 'damperChassisX', 'damperChassisY', 'damperChassisZ', ...
    'upperFrontLeg_N', 'upperRearLeg_N', 'lowerFrontLeg_N', 'lowerRearLeg_N', 'tieRod_N'});   % leg axial forces, + tension
writetable(T, fullfile(od, 'MR002F_upright_rocker_loads.csv'));
fprintf('loads: %d rows; envelope: UBJ %.0f N, LBJ %.0f N, tie rod %.0f N, pushrod %.0f N, damper %.0f N, rocker pivot %.0f N\n', height(T), ...
    max(T.UBJ_N), max(T.LBJ_N), max(T.TRO_N), max(abs(T.pushrod_N)), max(abs(T.damper_N)), max(T.rockerPivot_N));
fr = startsWith(T.wheel, 'F');
fprintf('front leg envelope (|axial| N): UF %.0f, UR %.0f, LF %.0f, LR %.0f, tie %.0f\n', max(abs(T.upperFrontLeg_N(fr))), ...
    max(abs(T.upperRearLeg_N(fr))), max(abs(T.lowerFrontLeg_N(fr))), max(abs(T.lowerRearLeg_N(fr))), max(abs(T.tieRod_N(fr))));
% application points for the study (left corners, car frame, mm)
pts = {};
for ax = 'FR'
    hp = cor.(ax).hp;
    pts = [pts; {[ax 'UBJ'], hp.upper.ballJoint0; [ax 'LBJ'], hp.lower.ballJoint0; [ax 'TRO'], hp.tie.outer0; [ax 'WC'], hp.wheel.center0; ...
        [ax 'CP'], hp.wheel.center0 - [0 0 hp.wheel.staticRadius]; [ax 'BCP'], hp.bellcrank.pivot; [ax 'BCPR'], hp.bellcrank.pushrodArmPoint0; [ax 'BCDA'], hp.bellcrank.damperArmPoint0; ...
        [ax 'DCP'], hp.damper.chassisPoint; [ax 'PRO'], hp.pushrod.inboardOnArm}]; %#ok<AGROW>
end
TP = cell2table([pts(:, 1), num2cell(cell2mat(pts(:, 2)))], 'VariableNames', {'point', 'X', 'Y', 'Z'}); writetable(TP, fullfile(od, 'MR002F_load_points.csv'));
% ---- geometry for the STEP generator ----
FM = frameMacroModel(fullfile(od, 'MR002F_variables.txt'));
G = struct(); G.X = FM.X; G.E = FM.E; G.member = FM.members.name(FM.elMember); G.class = FM.members.ruleClass(FM.elMember); G.role = FM.members.role(FM.elMember);
G.V = V; G.hpF = hpF; G.hpR = hpR; G.tyre = struct('R', 1000 * car.geometry.wheelRadius_m, 'W', 1000 * car.geometry.tireSectionWidth_m, 'rimR', 1000 * getfield_or(car.geometry, 'rimRadius_m', 0.1651));
G.loadPoint = FM.loadPoint; G.loadNode = FM.loadNode;
fid = fopen(fullfile(od, 'MR002F_geometry.json'), 'w'); fprintf(fid, '%s', jsonencode(G)); fclose(fid);
fprintf('EXPORT DONE %s\n', datestr(now));
