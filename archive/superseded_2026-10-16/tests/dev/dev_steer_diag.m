% dev_steer_diag: why does v6 with a 160 mm rack not reach the hairpin in steeringSystem?
setup;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
fid = fopen(fullfile(root, 'tests', 'results', 'steer_diag.txt'), 'w');
car = carDefault(); car.steering.rackTravel_mm = 160; car = carDerive(car); d = car.derived;
[hpF, ~] = carHardpoints(car); dF = deriveCornerGeometry(hpF); racks = linspace(0, 80, 9);
for k = 2:9
    [pA, fA] = solveCornerPose(hpF, dF, 0, racks(k)); [pB, fB] = solveCornerPose(hpF, dF, 0, -racks(k));
    tA = NaN; tB = NaN;
    if fA.converged, [~, tA] = computeCamberToe(pA.spinAxis, hpF.side); end
    if fB.converged, [~, tB] = computeCamberToe(pB.spinAxis, hpF.side); end
    fprintf(fid, 'rack %5.1f  toeA %7.2f (conv %d)  toeB %7.2f (conv %d)\n', racks(k), tA, fA.converged, tB, fB.converged);
end
vp = carToVp(car);
fprintf(fid, 'derived: maxSteerOuter %.2f inner %.2f, steerPerRackMm %.4f, hairpin need %.2f\n', d.maxSteerOuter_deg, d.maxSteerInner_deg, d.steerPerRackMm_degPerMm, hairpinSteerNeed(vp.wheelbase, vp.trackFront, vp.overallWidthMm));
S = steeringSystem(car, struct('ayG', 1.2));
fprintf(fid, 'steeringSystem: hairpinOk %d, rackForHairpin %.2f, outer vs rack:\n', S.ratio.hairpinOk, S.ratio.rackForHairpin_mm);
fprintf(fid, '%6.1f %7.2f\n', S.ratio.outerSteerVsRack.');
fclose(fid);
disp('steer_diag done');
