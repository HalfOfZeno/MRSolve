warning('off','all'); car = carDefault(); a1 = runAllEvents(car); car.powertrain.driveline.shiftCutInQSS = false; a0 = runAllEvents(car);
fprintf('accel %.3f -> %.3f s (shift cut)  skidpad %.3f -> %.3f  autocross %.3f -> %.3f  endurance lap %.3f -> %.3f\n', a0.summary.accel_s, a1.summary.accel_s, a0.summary.skidpad_s, a1.summary.skidpad_s, a0.summary.autocross_s, a1.summary.autocross_s, a0.summary.endurance_lap_s, a1.summary.endurance_lap_s);
g = a1.accel.res.gear; fprintf('accel gears %s, upshifts %d\n', mat2str(unique(g)'), nnz(diff(g) > 0));
g = a1.autocross.res.gear; fprintf('autocross gears %s, upshifts %d, downshifts %d\n', mat2str(unique(g)'), nnz(diff(g) > 0), nnz(diff(g) < 0));
veh = a1.veh; S = shift_schedule(veh.engine, veh.driveline, veh.wheel_radius);
fprintf('upshift speeds [m/s]: %s   (km/h: %s)\n', mat2str(S.V_up, 4), mat2str(S.V_up*3.6, 4));
V = 5:5:40; [Fx, rpm, gr] = wheel_force_at_speed(V, veh.engine, veh.driveline, veh.wheel_radius); disp([V' Fx' rpm' gr' S.gear(V)' S.rpm(V, S.gear(V))']);
g = a1.endurance.res.gear; fprintf('endurance gears %s, upshifts %d, downshifts %d; shift time charged ~%.2f s/lap\n', mat2str(unique(g)'), nnz(diff(g) > 0), nnz(diff(g) < 0), nnz(diff(g) > 0) * veh.driveline.shift_cut_s);
disp('DONE');
