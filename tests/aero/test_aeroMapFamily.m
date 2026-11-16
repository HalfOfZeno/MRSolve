function tests = test_aeroMapFamily
%TEST_AEROMAPFAMILY The aero chat's map interface (Handoffs/MR003_aero_MRSolve_map_interface_r0.md section 4,
% 16 Nov 2026): the family loader and selector, aeroConfig keeping a supplied map, pitch sensitivity off with a real
% map, the unclamped CoP, the itemised convention (equivalent CoP, cfdFactor on lift only), the tyre in the ride height.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
d = tempname; mkdir(d); tc.TestData.dir = d;
[HF, HR] = ndgrid([5 10 20 35 50 60], [15 25 45 55 70]); hF = HF(:); hR = HR(:);
% 'full': ride-height dependent, two FW clearances and one hole map at the nominal clearance (80)
mk = @(name, ClA, CdA, CoP, ClAF, z) writetable(table(hF, hR, ClA, CdA, CoP, ClAF, ClA - ClAF, z, 'VariableNames', ...
    {'hF_mm', 'hR_mm', 'ClA', 'CdA', 'CoP', 'ClA_F', 'ClA_R', 'z_drag_m'}), fullfile(d, name));
c1 = 4 - 0.01 * hF - 0.005 * hR; mk('full_FW70_MM.csv', c1, 1.3 + 0 * hF, 0.46 + 0.001 * hF, 0.47 * c1, 0.55 + 0 * hF);
c2 = 4.4 - 0.01 * hF - 0.005 * hR; mk('full_FW90_MM.csv', c2, 1.4 + 0 * hF, 0.48 + 0.001 * hF, 0.49 * c2, 0.55 + 0 * hF);
c3 = 4.2 - 0.01 * hF - 0.005 * hR; mk('full_FW80_MM.csv', c3, 1.35 + 0 * hF, 0.47 + 0.001 * hF, 0.48 * c3, 0.55 + 0 * hF);
c4 = c3 + 0.3; mk('full_FW80_HM.csv', c4, 1.42 + 0 * hF, 0.50 + 0.001 * hF, 0.51 * c4, 0.55 + 0 * hF);
mk('front_FW80_MM.csv', 1.2 + 0 * hF, 0.62 + 0 * hF, 1.30 + 0 * hF, 1.30 * 1.2 + 0 * hF, 0.30 + 0 * hF);   % share > 1
mk('flat_FW80_MM.csv', 3.0 + 0 * hF, 1.2 + 0 * hF, 0.45 + 0 * hF, 0.45 * 3 + 0 * hF, 0 * hF);
I = table({'full'; 'full'; 'full'; 'full'; 'front'; 'wings'}, [70; 90; 80; 80; 80; 80], {'M'; 'M'; 'M'; 'H'; 'M'; 'M'}, {'M'; 'M'; 'M'; 'M'; 'M'; 'M'}, ...
    {'full_FW70_MM.csv'; 'full_FW90_MM.csv'; 'full_FW80_MM.csv'; 'full_FW80_HM.csv'; 'front_FW80_MM.csv'; 'flat_FW80_MM.csv'}, ...
    repmat({'lowOrder_isolatedElement_CFDequivalent'}, 6, 1), 0.8 * ones(6, 1), 0.1 * ones(6, 1), -0.62 * ones(6, 1), 80 * ones(6, 1), ...
    repmat({'test family'}, 6, 1), 'VariableNames', {'config', 'hFW0_mm', 'FW_hole', 'RW_hole', 'file', 'basis', ...
    'cfdFactor_recommended', 'cfdFactor_sd', 'xFWlow_m', 'hUT0_mm', 'source'});
writetable(I, fullfile(d, 'index.csv'));
tc.TestData.fam = aeroMapFamily(fullfile(d, 'index.csv'));
car = buildCar('MR002G'); tc.TestData.car = car;
end

function teardownOnce(tc)
rmdir(tc.TestData.dir, 's');
end

function testLoaderReadsEveryFile(tc)
F = tc.TestData.fam;
verifyEqual(tc, numel(F.maps), 6);
for k = 1:6
    m = F.maps{k};
    verifyFalse(tc, m.gridded); verifyFalse(tc, startsWith(lower(m.source), 'flat'));
    verifyEqual(tc, size(m.ClA_F), size(m.ClA)); verifyEqual(tc, m.cfdFactor_recommended, 0.8);
end
fr = F.maps{5}; verifyEqual(tc, fr.CoP(1), 1.30, 'AbsTol', 1e-12, 'the CoP stays unclamped (front config share > 1)');
end

function testSelectorExactBlendAndHoleDelta(tc)
F = tc.TestData.fam;
m80 = aeroMapSelect(F, 'full', 80); verifyEqual(tc, m80.ClA, F.maps{3}.ClA);
m = aeroMapSelect(F, 'full', 75);            % between 70 and 80 on the nominal family (70 / 80 / 90): halfway
w = 0.5; verifyEqual(tc, m.ClA, (1 - w) * F.maps{1}.ClA + w * F.maps{3}.ClA, 'AbsTol', 1e-12);
front = (1 - w) * F.maps{1}.ClA .* F.maps{1}.CoP + w * F.maps{3}.ClA .* F.maps{3}.CoP;
verifyEqual(tc, m.CoP .* m.ClA, front, 'AbsTol', 1e-12, 'CoP blends through the front load');
mh = aeroMapSelect(F, 'full', 75, 'H', 'M');  % + (H - M) at the nominal clearance 80
verifyEqual(tc, mh.ClA, m.ClA + F.maps{4}.ClA - F.maps{3}.ClA, 'AbsTol', 1e-12);
verifyTrue(tc, contains(mh.source, 'hole delta'));
end

function testAeroConfigKeepsASuppliedMap(tc)
car = tc.TestData.car; car.aero.pitch_sensitivity_CL_per_g = 0.2; car.aero.pitch_sensitivity_CD_per_g = 0.1;
mp = aeroMapSelect(tc.TestData.fam, 'full', 80);
c = aeroConfig(car, 'full', struct('map', struct('full', mp), 'cop', 0.30));
verifyTrue(tc, c.aero.map.enabled); verifyTrue(tc, aeroHasRealMap(c.aero));
verifyEqual(tc, [c.aero.pitch_sensitivity_CL_per_g c.aero.pitch_sensitivity_CD_per_g], [0 0]);
hF0 = c.aero.rideHeightFront_mm; hR0 = c.aero.rideHeightRear_mm;
[HR, HF] = meshgrid(mp.hR_mm, mp.hF_mm);
verifyEqual(tc, c.aero.CL * c.aero.A, interp2(HR, HF, mp.ClA, hR0, hF0), 'RelTol', 1e-12, 'CL is the RAW map at the static heights');
verifyEqual(tc, c.aero.CoP_front_frac, interp2(HR, HF, mp.CoP, hR0, hF0), 'AbsTol', 1e-12, 'the map owns the balance (opts.cop ignored)');
c2 = car; c2.aero.maps.full = mp; c2 = aeroConfig(c2, 'full');      % the same through car.aero.maps
verifyEqual(tc, c2.aero.CL, c.aero.CL);
n = aeroConfig(c2, 'none'); verifyFalse(tc, n.aero.map.enabled, '''none'' never uses a map');
end

function testFlatValuedMapMatchesTheConstants(tc)
car = tc.TestData.car;
cc = aeroConfig(car, 'full', struct('cop', 0.45, 'full', struct('ClA', 3.0, 'CdA', 1.2)));
mp = tc.TestData.fam.maps{6}; mp.source = 'test map with flat values';  % flat VALUES, but the label must not start with 'flat'
cm = aeroConfig(car, 'wings', struct('map', struct('wings', mp)));
cm.mass.components = cc.mass.components; cm = carRederiveTotals(cm);   % same mass rows, only the aero path differs
vc = build_vehicle(carDerive(cc)); vm = build_vehicle(carDerive(cm));
V = [10 20 30]; ax = [3 0 -12];
[Fd1, Dr1, ~, cop1] = aero_converged(vc, V, ax); [Fd2, Dr2, ~, cop2] = aero_converged(vm, V, ax);
verifyEqual(tc, Fd2, Fd1, 'RelTol', 1e-12); verifyEqual(tc, Dr2, Dr1, 'RelTol', 1e-12); verifyEqual(tc, cop2, cop1, 'AbsTol', 1e-12);
end

function testItemisedEqualsCopWhenNoDragMoment(tc)
mp = tc.TestData.fam.maps{6}; ap = tc.TestData.car.aero; ap.cfdFactor = 0.8;
ap.map = mp; ap.map.source = 'test'; ap.map.wheelbase_m = 1.55;
[a1, d1, c1] = aeroMap(ap, 30, 40);
ap.map.convention = 'itemised'; [a2, d2, c2] = aeroMap(ap, 30, 40);
verifyEqual(tc, [a2 d2 c2], [a1 d1 c1], 'AbsTol', 1e-12);
end

function testItemisedDragMomentAndCfdOnLiftOnly(tc)
mp = tc.TestData.fam.maps{6}; ap = tc.TestData.car.aero; WB = 1.55;
mp.ClA(:) = 1.0; mp.ClA_F(:) = 0.5; mp.CdA(:) = 1.0; mp.zDrag_m(:) = 1.0; mp.convention = 'itemised'; mp.wheelbase_m = WB; mp.source = 'test';
ap.map = mp; ap.cfdFactor = 0.8; q = 0.5 * 1.225 * 25^2;
[ClA, CdA, cop] = aeroMap(ap, 35, 45);
verifyEqual(tc, CdA, 1.0, 'AbsTol', 1e-12, 'drag raw');
verifyEqual(tc, q * ClA * cop, q * (0.8 * 0.5 - 1.0 * 1.0 / WB), 'AbsTol', 1e-9, 'front = cfd*ClA_F - CdA*z/WB');
ap.map.zDrag_m(:) = 0; [ClA0, ~, cop0] = aeroMap(ap, 35, 45);
verifyEqual(tc, q * (ClA0 * cop0 - ClA * cop), q * 1.0 * 1.0 / WB, 'AbsTol', 1e-9, 'the drag moment unloads the front by q CdA z / WB (~247 N at 25 m/s)');
verifyGreaterThan(tc, q / WB, 240);
end

function testFrontConfigUnloadsTheRear(tc)
car = tc.TestData.car; mp = aeroMapSelect(tc.TestData.fam, 'front', 80);
c = aeroConfig(car, 'front', struct('map', struct('front', mp)));
[~, ~, cop] = aeroMap(c.aero, 35, 45);
verifyGreaterThan(tc, cop, 1, 'front share > 1: rear axle aero load negative, no clamp');
end

function testPitchSensitivityIsNotAppliedOnAMap(tc)
car = tc.TestData.car; mp = aeroMapSelect(tc.TestData.fam, 'full', 80);
c = aeroConfig(car, 'full', struct('map', struct('full', mp)));
c.aero.pitch_sensitivity_CL_per_g = 0.3;           % set back by hand: the guard must still ignore it with the map
[F1, D1] = aero_forces(20, c.aero, -10, [30 40]);
c.aero.pitch_sensitivity_CL_per_g = 0; [F0, D0] = aero_forces(20, c.aero, -10, [30 40]);
verifyEqual(tc, [F1 D1], [F0 D0], 'RelTol', 1e-12);
end

function testRideHeightIncludesTheTyre(tc)
car = tc.TestData.car; mp = aeroMapSelect(tc.TestData.fam, 'full', 80);
c = aeroConfig(car, 'full', struct('map', struct('full', mp)));
veh = build_vehicle(carDerive(c));
[Fd, ~, h, cop, info] = aero_converged(veh, 25, 0);
k = veh.kin; s = 1 + [k.wheelRateF_Npmm k.wheelRateR_Npmm] / k.tyreRate_Npmm;
verifyEqual(tc, h, [c.aero.rideHeightFront_mm c.aero.rideHeightRear_mm] - s .* [info.travelF_mm info.travelR_mm], 'AbsTol', 1e-12);
verifyGreaterThan(tc, Fd, 0); verifyTrue(tc, isfinite(cop));
end
