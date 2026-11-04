% dev_mr004_transient_check (4 Nov 2026): is the 36-state model's +6 % yaw-rate gain over the rigid 28-state model the
% tyre's vertical compliance (physics) or an implementation error? With a near-rigid tyre (kt x 20, wheel hop ~70 Hz)
% the unsprung-DOF model must converge to the rigid one. Then the sensitivity to kt itself.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004');
car = carMR004(struct('frame', false)); o = struct('useMex', false);
kt0 = car.tires.verticalRate_Npmm;
r0 = maneuverStepSteer(car, 15, 0.8, o);
c1 = car; c1.transient.unsprungDof = true; r1 = maneuverStepSteer(c1, 15, 0.8, o);
c2 = c1; c2.tires.verticalRate_Npmm = 20 * kt0; r2 = maneuverStepSteer(c2, 15, 0.8, o);
c3 = c1; c3.tires.verticalRate_Npmm = 0.7 * kt0; r3 = maneuverStepSteer(c3, 15, 0.8, o);
fmt = '%-28s rSS %6.2f deg/s  peak %6.2f  t90 %.3f s  ayPeak %.3f g\n';
fprintf(fmt, 'rigid (28 states)', r0.rSS_degps, r0.rPeak_degps, r0.responseTime_s, r0.ayPeak_g);
fprintf(fmt, sprintf('unsprung DOF, kt %.0f', kt0), r1.rSS_degps, r1.rPeak_degps, r1.responseTime_s, r1.ayPeak_g);
fprintf(fmt, sprintf('unsprung DOF, kt %.0f', 20 * kt0), r2.rSS_degps, r2.rPeak_degps, r2.responseTime_s, r2.ayPeak_g);
fprintf(fmt, sprintf('unsprung DOF, kt %.0f', 0.7 * kt0), r3.rSS_degps, r3.rPeak_degps, r3.responseTime_s, r3.ayPeak_g);
fprintf('stiff-tyre DOF vs rigid: rSS %+.1f %%, ayPeak %+.1f %%\n', 100 * (r2.rSS_degps / r0.rSS_degps - 1), 100 * (r2.ayPeak_g / r0.ayPeak_g - 1));
save(fullfile(out, 'transient_check.mat'), 'r0', 'r1', 'r2', 'r3', 'kt0');
fprintf('TRANSIENT CHECK DONE %s\n', datestr(now));
