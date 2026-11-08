function tests = test_applyFundamentals
%TEST_APPLYFUNDAMENTALS The fundamentals switch strips the MR002-MR005 corner-solve layers and keeps the solve runnable.
tests = functiontests(localfunctions);
end
function testStripsLayers(tc)
c = applyFundamentals(carMR002Eref());
for f = {'cornerBoxFront_mm', 'cornerBoxRear_mm', 'actuationKeepOutFront', 'actuationKeepOutRear', 'actuationPointZFront_mm', 'lowerMfFloorLineFront_mm'}
    verifyFalse(tc, isfield(c.chassis, f{1}), f{1});
end
verifyEqual(tc, c.chassis.pickupStandoff_mm, [15 40]);
verifyFalse(tc, isfield(c.design, 'toeLinkCap')); verifyTrue(tc, c.design.fundamentals);
end
function testDefaultOrderAndWiderBox(tc)
c0 = carMR002Eref(); c1 = applyFundamentals(c0);
T = rankedTargets(c1, ''); verifyEqual(tc, T.front.corner(1).metric, 'rollCamber');   % points order (no bandsFirst)
rp0 = rankedParams(c0, 'front'); rp1 = rankedParams(c1, 'front');
[~, lb0, ub0] = rankedCornerVariables(hpToCorner(c0.geometry.hpFront, rp0, 'front'), rp0);
[~, lb1, ub1] = rankedCornerVariables(hpToCorner(c1.geometry.hpFront, rp1, 'front'), rp1);
verifyGreaterThan(tc, ub1(5) - lb1(5), ub0(5) - lb0(5));                              % inboard pickup Y band widened
end
