function tests = test_manufacturing
%TEST_MANUFACTURING Manufacturing outputs (14 Oct 2026): the dimensioned
% corner drawings (cad/cornerDrawing.m, cad/exportDrawings.m) and the
% setup sheet (report/setupSheet.m).
tests = functiontests(localfunctions);
end

function d = tmpDir(stem)
d = fullfile(tempdir, sprintf('%s_%s', stem, char(datetime('now', 'Format', 'HHmmssSSS'))));
end

function testCornerDrawingBuilds(testCase)
car = carDerive(carDefault());
fig = figure('Visible', 'off', 'Position', [100 100 1400 1000]);
cleanup = onCleanup(@() close(fig));
H = cornerDrawing(fig, car, 'front');
verifyTrue(testCase, isfield(H, 'ax') && numel(H.ax) == 3);             % front / side / top views
verifyTrue(testCase, isfield(H, 'members') && height(H.members) >= 5);  % four wishbone legs + tie rod (+ pushrod / damper)
% every member length is the distance between its hardpoints at ride
verifyTrue(testCase, all(H.members.Length_mm > 20 & H.members.Length_mm < 700));
H2 = cornerDrawing(fig, car, 'rear', struct('theme', 'dark'));
verifyTrue(testCase, height(H2.members) >= 5);
end

function testDrawingsWithTubeSchedule(testCase)
car = carDerive(carDefault());
S = suspensionStructure(car, struct('V', 0:5:40));
fig = figure('Visible', 'off', 'Position', [100 100 1400 1000]);
cleanup = onCleanup(@() close(fig));
H = cornerDrawing(fig, car, 'front', struct('structure', S));
verifyTrue(testCase, isfield(H, 'tubes') && ~isempty(H.tubes));
end

function testExportDrawingsWritesFiles(testCase)
car = carDerive(carDefault());
folder = tmpDir('drawings');
files = exportDrawings(car, folder);
verifyEqual(testCase, numel(files), 4);
verifyTrue(testCase, all(cellfun(@isfile, files)));
rmdir(folder, 's');
end

function testSetupSheet(testCase)
car = carDerive(carDefault());
file = fullfile(tmpDir('setup'), 'setup.xlsx');
out = setupSheet(car, file);
verifyTrue(testCase, isfile(out.file) && isfile(out.md));
sh = sheetnames(out.file);
verifyTrue(testCase, all(ismember({'Springs', 'AntiRollBars', 'Dampers', 'Alignment', 'Brakes', 'Driveline', 'Aero', 'Tyres', 'Notes'}, sh)));
T = out.sheets.Springs;
verifyEqual(testCase, height(T), 2);
verifyTrue(testCase, all(T.CompressionAtRide_mm > 0));                 % the springs carry the sprung corner load
verifyEqual(testCase, T.Rate_Npmm(1), car.setup.springRateFront_Npmm);
% the catalogue step is the nearest real spring
lbin = 0.175127;
verifyLessThanOrEqual(testCase, abs(T.CatalogueRate_Npmm(1) - T.Rate_Npmm(1)), 25 * lbin / 2 + 1e-9);
A = out.sheets.AntiRollBars;
verifyGreaterThan(testCase, A.SolidBarDiameter_mm(1), 5);               % a 130 N m/deg front bar is a real bar
verifyEqual(testCase, A.SolidBarDiameter_mm(2), 0);                     % no rear bar
% round trip: the bar diameter gives back the wheel stiffness
G = 80e3; J = pi * A.SolidBarDiameter_mm(1)^4 / 32;
Kt = G * J / A.BarLength_mm(1);                                         % N mm / rad
Kw = Kt * (A.Track_mm(1) * A.LinkMotionRatio(1) / A.Arm_mm(1))^2 / 1e3 * pi / 180;   % N m / deg roll stiffness
verifyEqual(testCase, Kw, A.K_at_wheels_NmPerDeg(1), 'RelTol', 1e-6);
rmdir(fileparts(out.file), 's');
end
