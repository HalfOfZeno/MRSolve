% n008: "decoupled steering" read as front / rear steer decoupling = rear-wheel steer (FS 2027 T 2.8.11: <= 6 deg with mechanical stops)
% baseline case (gain 0, compiled path) + the hairpin geometry; the non-zero gains run as separate jobs (n011..) on the MATLAB path
rwsGain = 0; eval(fileread(fullfile(NV, 'nvRwsCase.m')));
% hairpin: front steer needed on the tightest FS 2027 autocross turn (D 6.1.1: minimum turning diameter 9 m -> outside radius 4.5 m)
d = carDerive(carB); Rc = 4.5 - M1.tF / 2;
fprintf('rack-limited steer: outer %.1f inner %.1f deg; kinematic (Ackermann) steer at the car centre path R = %.2f m: %.1f deg; with 6 deg counter-phase rear steer the same turn centre needs %.1f deg (tan df + tan dr = L/R)\n', ...
    d.derived.maxSteerOuter_deg, d.derived.maxSteerInner_deg, Rc, rad2deg(atan(M1.L / Rc)), rad2deg(atan(M1.L / Rc - tand(6))));
