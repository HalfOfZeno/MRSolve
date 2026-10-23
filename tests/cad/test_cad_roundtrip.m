function tests = test_cad_roundtrip
%TEST_CAD_ROUNDTRIP Phase 3: hardpoints -> CAD spreadsheet -> hardpoints.
tests = functiontests(localfunctions);
end

function f = tmpFile(stem)
f = fullfile(tempdir, sprintf('%s_%s.xlsx', stem, char(datetime('now', 'Format', 'HHmmssSSS'))));
end

function testExportWritesThreeSheets(testCase)
car = carDefault(); f = tmpFile('hp_export');
out = hardpointsToXlsx(car, f);
verifyTrue(testCase, isfile(f));
sh = sheetnames(f);
verifyTrue(testCase, all(ismember({'Coordinates', 'Team Variables', 'Global Variables', 'Both Sides', 'Vehicle'}, sh)));
% Both Sides: every point twice, the right side mirrored in Y, rocker axis as two points per corner (8 Oct 2026)
BS = out.bothSides;
verifyEqual(testCase, nnz(strcmp(BS.Side, 'Left')), nnz(strcmp(BS.Side, 'Right')));
L = BS(strcmp(BS.Side, 'Left'), :); R = BS(strcmp(BS.Side, 'Right'), :);
verifyEqual(testCase, R.("Y (mm)"), -L.("Y (mm)")); verifyEqual(testCase, R.("X (mm)"), L.("X (mm)")); verifyEqual(testCase, R.("Z (mm)"), L.("Z (mm)"));
verifyEqual(testCase, nnz(contains(L.("Hardpoint Description"), 'Rocker Pivot Axis Point')), 4);
verifyEqual(testCase, height(out.teamVariables), numel(teamVariableMap()));
verifyTrue(testCase, any(strcmp(out.teamVariables.("Solidworks Global Variable"), 'FLCAI_X')));
% v6 has tilted wishbone axes: the sketch's shared-Z legs cannot express it -> CHECK notes
verifyGreaterThan(testCase, numel(out.checks), 0);
T = out.coordinates;
verifyGreaterThanOrEqual(testCase, height(T), 2 * 12);
% the exported legs are ordered by X (front = smaller X) for every wishbone
for m = {'Front Lower', 'Front Upper', 'Rear Lower', 'Rear Upper'}
    iF = strcmp(T.("Hardpoint Description"), [m{1} ' Wishbone Inboard (Front)']); iR = strcmp(T.("Hardpoint Description"), [m{1} ' Wishbone Inboard (Rear)']);
    verifyLessThan(testCase, T.("X (mm)")(iF), T.("X (mm)")(iR));
end
verifyTrue(testCase, any(strcmp(T.("Hardpoint Description"), 'Front Lower Wishbone Outboard (LBJ)')));
verifyTrue(testCase, any(strcmp(T.("Hardpoint Description"), 'Rear Toe-Link Inboard')));
verifyEqual(testCase, height(out.variables), 3 * height(T));
verifyTrue(testCase, any(strcmp(out.variables.("Solidworks Global Variable"), 'FUBJO_X')));
% the exported LBJ is the hardpoint file's LBJ
i = strcmp(T.("Hardpoint Description"), 'Front Lower Wishbone Outboard (LBJ)');
verifyEqual(testCase, [T.("X (mm)")(i) T.("Y (mm)")(i) T.("Z (mm)")(i)], car.geometry.hpFront.lower.ballJoint0, 'AbsTol', 1e-9);
delete(f);
end

function testRoundTripIsExact(testCase)
car = carDefault(); f = tmpFile('hp_rt');
hardpointsToXlsx(car, f);
[c2, info] = hardpointsFromXlsx(f, carDefault());
verifyEmpty(testCase, info.ignored);
for c = {'hpFront', 'hpRear'}
    a = car.geometry.(c{1}); b = c2.geometry.(c{1});
    for m = {'upper', 'lower'}
        verifyEqual(testCase, b.(m{1}).ballJoint0, a.(m{1}).ballJoint0, 'AbsTol', 1e-9);
        verifyEqual(testCase, b.(m{1}).axisPoint, a.(m{1}).axisPoint, 'AbsTol', 1e-9);
        verifyEqual(testCase, b.(m{1}).axisDir, a.(m{1}).axisDir / norm(a.(m{1}).axisDir), 'AbsTol', 1e-9);
        verifyEqual(testCase, b.(m{1}).legSpread, a.(m{1}).legSpread, 'AbsTol', 1e-9);
    end
    verifyEqual(testCase, b.tie.outer0, a.tie.outer0, 'AbsTol', 1e-9); verifyEqual(testCase, b.tie.inner0, a.tie.inner0, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.wheel.center0, a.wheel.center0, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.pushrod.inboardOnArm, a.pushrod.inboardOnArm, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.bellcrank.pivot, a.bellcrank.pivot, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.bellcrank.damperArmPoint0, a.bellcrank.damperArmPoint0, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.damper.chassisPoint, a.damper.chassisPoint, 'AbsTol', 1e-9);
    verifyEqual(testCase, b.compliance, a.compliance);                     % untouched
end
% the rear lower legPoints now lie ON the pivot axis (they were drawing points before)
L = c2.geometry.hpRear.lower;
for k = 1:2
    d = L.legPoints(k, :) - L.axisPoint; off = norm(d - dot(d, L.axisDir) * L.axisDir);
    verifyLessThan(testCase, off, 1e-9);
end
verifyFalse(testCase, isfield(c2, 'derived'));
delete(f);
end

function testImportedCarSolvesTheSame(testCase)
% the imported geometry must give the same corner kinematics (the drawing
% legPoints are not part of the solve)
car = carDefault(); f = tmpFile('hp_solve');
hardpointsToXlsx(car, f); c2 = hardpointsFromXlsx(f, carDefault()); delete(f);
d1 = carDerive(car, 'standard'); d2 = carDerive(c2, 'standard');
verifyEqual(testCase, d2.derived.sweepFront.camberDeg, d1.derived.sweepFront.camberDeg, 'AbsTol', 1e-6);
verifyEqual(testCase, d2.derived.sweepRear.toeDeg, d1.derived.sweepRear.toeDeg, 'AbsTol', 1e-6);
verifyEqual(testCase, d2.derived.rcHeightFront_m, d1.derived.rcHeightFront_m, 'AbsTol', 1e-9);
end

function testLegOrderIsEnforced(testCase)
% legs listed with the (Front) row at the larger X are swapped with a warning
car = carDefault(); f = tmpFile('hp_legs');
rows = {
    'Front Lower Wishbone Inboard (Front)', 150, 250, 120
    'Front Lower Wishbone Inboard (Rear)',  -150, 250, 120
    };
writetable(cell2table(rows, 'VariableNames', {'Hardpoint Description', 'X (mm)', 'Y (mm)', 'Z (mm)'}), f, 'Sheet', 'Coordinates');
warning('off', 'hardpointsFromXlsx:check'); c = onCleanup(@() warning('on', 'hardpointsFromXlsx:check'));
[c2, info] = hardpointsFromXlsx(f, car); delete(f);
verifyEqual(testCase, c2.geometry.hpFront.lower.axisDir, [1 0 0], 'AbsTol', 1e-9);
verifyTrue(testCase, any(contains(info.warnings, 'swapped')));
end

function testTeamSheetLayoutImports(testCase)
% the team's hand-made layout: only Description / X / Y / Z, their names,
% no suite-field column, and no pushrod / bellcrank / damper rows
car = carDefault(); f = tmpFile('hp_team');
hpF = car.geometry.hpFront;
rows = {
    'Front Lower Wishbone Outboard (LBJ)',  10, 540, 120
    'Front Lower Wishbone Inboard (Front)', -150, 250, 120
    'Front Lower Wishbone Inboard (Rear)',  150, 250, 120
    'Front Upper Wishbone Outboard (UBJ)',  -15, 520, 310
    'Front Upper Wishbone Inboard (Front)', -120, 280, 285
    'Front Upper Wishbone Inboard (Rear)',  120, 280, 285
    'Tie-Rod Outboard (Steering)',          -80, 530, 160
    'Tie-Rod Inboard (Rack End)',           -80, 265, 160
    'Some Bracket Nobody Models',           0, 0, 0
    };
T = cell2table(rows, 'VariableNames', {'Hardpoint Description', 'X (mm)', 'Y (mm)', 'Z (mm)'});
% ...and their SolidWorks variable block beside it, disagreeing on the tie-rod height (as the real file does)
vb = {'FLBJO_X', 'X', 10; 'FL_Z', 'Z', 120; 'FLCAI_X', 'X', 150; 'TRO_Z', 'Z', 270; 'TRI_Y', 'Y', 265; 'FUBJO_X', 'X', 15};
T.("Gap") = repmat({''}, height(T), 1);
T.("Solidworks Global Variable") = [vb(:, 1); repmat({''}, height(T) - size(vb, 1), 1)];
T.("Axis") = [vb(:, 2); repmat({''}, height(T) - size(vb, 1), 1)];
T.("Value(mm)") = [cell2mat(vb(:, 3)); nan(height(T) - size(vb, 1), 1)];
writetable(T, f, 'Sheet', 'Coordinates');
warning('off', 'hardpointsFromXlsx:variableBlock'); warning('off', 'hardpointsFromXlsx:check');
c = onCleanup(@() warning('on', 'hardpointsFromXlsx:variableBlock'));
[c2, info] = hardpointsFromXlsx(f, car); delete(f);
verifyEqual(testCase, numel(info.variableMismatches), 1);                              % TRO_Z 270 vs 160
verifyTrue(testCase, contains(info.variableMismatches{1}, 'TRO_Z'));
verifyTrue(testCase, any(contains(info.warnings, 'pushrod')));                          % wishbones moved, pushrod kept
verifyEqual(testCase, c2.geometry.hpFront.lower.ballJoint0, [10 540 120]);
verifyEqual(testCase, c2.geometry.hpFront.lower.axisPoint, [0 250 120], 'AbsTol', 1e-9);
verifyEqual(testCase, c2.geometry.hpFront.lower.axisDir, [1 0 0], 'AbsTol', 1e-9);
verifyEqual(testCase, c2.geometry.hpFront.lower.legSpread, 300, 'AbsTol', 1e-9);
verifyEqual(testCase, c2.geometry.hpFront.tie.inner0, [-80 265 160]);
verifyEqual(testCase, c2.geometry.hpFront.wheel.center0, hpF.wheel.center0);          % kept
verifyEqual(testCase, c2.geometry.hpFront.pushrod.inboardOnArm, hpF.pushrod.inboardOnArm);
verifyEqual(testCase, c2.geometry.hpRear, car.geometry.hpRear);                        % nothing about the rear in the sheet
verifyTrue(testCase, any(strcmp(info.kept, 'hpFront.pushrod.inboardOnArm')));
verifyEqual(testCase, info.ignored, {'Some Bracket Nobody Models'});
end
