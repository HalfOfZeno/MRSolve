function tests = test_cad_viewer
%TEST_CAD_VIEWER The posed-CAD viewer (viz/cad, 24 Oct 2026): placeholder
% model without STL files, poseCar, cadViewer + update, animateEvent,
% cadKinematicSweep.
tests = functiontests(localfunctions);
end

function car = fixture()
persistent C
if isempty(C), C = carDerive(carDefault(), 'standard'); end
car = C;
end

function testPlaceholderModelCoversTheCar(testCase)
M = cadModel(fixture(), struct('folder', tempname));          % no STL folder -> placeholders for everything
names = {M.parts.name};
for c = {'FL', 'FR', 'RL', 'RR'}
    verifyTrue(testCase, any(contains(names, ['wheel_' c{1}])), ['wheel ' c{1}]);
    verifyTrue(testCase, any(contains(names, ['upright_' c{1}])), ['upright ' c{1}]);
end
verifyTrue(testCase, any(strcmp(names, 'chassis')));
verifyEqual(testCase, M.nStl, 0);
verifyGreaterThan(testCase, M.nPlaceholder, 8);
end

function testPoseCarZeroAndTravel(testCase)
car = fixture();
M = cadModel(car, struct('folder', tempname));
P0 = poseCar(car, struct(), M);
wc = car.geometry.hpFront.wheel.center0;
% the viewer's world frame is right-handed with X FORWARD (the hardpoint frame has X rearward)
verifyEqual(testCase, P0.corner.FL.wheelCenter, wc .* [-1 1 1], 'AbsTol', 1e-6);
verifyEqual(testCase, P0.corner.FR.wheelCenter, wc .* [-1 -1 1], 'AbsTol', 1e-6);
P1 = poseCar(car, struct('travel_mm', [20 0 0 0]), M);
verifyEqual(testCase, P1.corner.FL.wheelCenter(3) - P0.corner.FL.wheelCenter(3), 20, 'AbsTol', 2);
verifyEqual(testCase, P1.corner.FR.wheelCenter(3), P0.corner.FR.wheelCenter(3), 'AbsTol', 1e-6);
P2 = poseCar(car, struct('steer_deg', 10), M);
verifyGreaterThan(testCase, abs(P2.corner.FL.steer_deg), 5);
end

function testViewerDrawsAndUpdates(testCase)
car = fixture();
fig = figure('Visible', 'off'); testCase.addTeardown(@() close(fig));
H = cadViewer(axes(fig), car, struct('cad', struct('folder', tempname), 'show', {{'forces', 'gripUse', 'loadHeat', 'slip', 'camber', 'rollCentre', 'aero'}}));
verifyTrue(testCase, isa(H.update, 'function_handle'));
info = H.update(struct('roll_deg', 2, 'V_mps', 20), struct('Fz', [700 900 800 1000], 'Fy', [500 700 600 800], 'util', [0.5 0.7 0.6 0.9]));
verifyTrue(testCase, isstruct(info.P));
verifyEqual(testCase, numel(info.util), 4);
end

function testAnimateStepSteerHeadless(testCase)
car = fixture();
out = animateEvent(car, 'stepSteer', struct('headless', true, 'fps', 5, 'maxFrames', 10, 'show', {{'gripUse', 'forces'}}));
verifyEqual(testCase, out.frames, 10);
verifyTrue(testCase, iscellstr(out.insight) && numel(out.insight) >= 4);
verifyEqual(testCase, height(out.limits), 4);
verifyTrue(testCase, all(out.limits.peakUtil >= 0 & out.limits.peakUtil <= 1.5));
end

function testKinematicSweepTable(testCase)
car = fixture();
out = cadKinematicSweep(car, 'front', struct('headless', true, 'maxFrames', 8, 'show', {{'rollCentre'}}));
verifyEqual(testCase, out.frames, 8);
verifyEqual(testCase, height(out.table), 8);
verifyTrue(testCase, all(isfinite(out.table.camber_deg)));
end
