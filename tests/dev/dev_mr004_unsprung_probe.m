% dev_mr004_unsprung_probe (4 Nov 2026): the built-up unsprung model and the 36-state transient model.
% 1. unsprungModel on MR003; 2. rigid vs unsprung-DOF step steer (must agree closely on a smooth road);
% 3. a 25 mm kerb under the left wheels at 15 m/s: wheel hop, tyre-load variation, lift.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); if ~isfolder(out), mkdir(out); end
car = carMR003();
[carU, U] = applyUnsprungModel(car);
for k = 1:4, fprintf('%s: %.2f kg, spin %.3f kg m2, CG %.3f m\n', U.corner(k).name, U.corner(k).mass_kg, U.corner(k).wheelInertia_kgm2, U.corner(k).cgHeight_m); end
disp(U.corner(1).components); disp(U.corner(3).components);
fprintf('car mass %.1f -> %.1f kg (unsprung placeholder rows %.1f kg each)\n', car.mass.total_kg, carU.mass.total_kg, car.mass.unsprungPerCorner_kg);
% 2. rigid vs DOF step steer
o1 = maneuverStepSteer(carU, 15, 0.8, struct('useMex', false));
c2 = carU; c2.transient.unsprungDof = true;
o2 = maneuverStepSteer(c2, 15, 0.8, struct('useMex', false));
fprintf('step steer 15 m/s 0.8 g: rigid  rSS %.2f peak %.2f deg/s, t90 %.3f s, ayPeak %.3f g\n', o1.rSS_degps, o1.rPeak_degps, o1.responseTime_s, o1.ayPeak_g);
fprintf('                         unsprung rSS %.2f peak %.2f deg/s, t90 %.3f s, ayPeak %.3f g\n', o2.rSS_degps, o2.rPeak_degps, o2.responseTime_s, o2.ayPeak_g);
% 3. kerb strike: straight at 15 m/s, 25 mm cosine kerb of 0.3 m radius under the left wheel track
c3 = c2; ty = carU.geometry.trackFront_m / 2;
c3.transient.road = struct('n', 2, 'X', [8 8 + carU.geometry.wheelbase_m] * 0, 'Y', [ty ty], 'R', [0.3 0.3], 'H', [0.025 0.025]);
c3.transient.road.X = [10 10];                    % both left wheels run over the same kerb at X = 10 m
man = struct('name', 'kerb', 'V0', 15, 'tEnd', 1.6, 'path', [], 'steerFcn', @(t) 0);
r3 = maneuverSim(c3, man, struct('useMex', false));
Fz = r3.Fz; fprintf('kerb: min / max Fz FL %.0f / %.0f N, RL %.0f / %.0f N (static %.0f / %.0f)\n', min(Fz(1, :)), max(Fz(1, :)), min(Fz(3, :)), max(Fz(3, :)), Fz(1, 1), Fz(3, 1));
fprintf('wheel hop frequency (front) %.1f Hz, (rear) %.1f Hz\n', sqrt((carU.tires.verticalRate_Npmm * 1000 + carDerive(carU).derived.wheelRateFront_Npmm * 1000) / U.corner(1).mass_kg) / (2 * pi), ...
    sqrt((carU.tires.verticalRate_Npmm * 1000 + carDerive(carU).derived.wheelRateRear_Npmm * 1000) / U.corner(3).mass_kg) / (2 * pi));
save(fullfile(out, 'unsprung_probe.mat'), 'U', 'o1', 'o2', 'r3');
fprintf('UNSPRUNG PROBE DONE %s\n', datestr(now));
