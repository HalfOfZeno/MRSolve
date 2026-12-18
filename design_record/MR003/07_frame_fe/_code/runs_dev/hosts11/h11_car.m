function [car0, CC0] = h11_car(Lq, S, cs, cc)
%H11_CAR The Step 6 car with the carSet values and the corner constraints applied, as stageCorners builds it in 'optimize'
% mode (and as runs/_dev/hosts10/R06A_probe_job.m does for its probe): rankedParams(car0, axle) is then the solve's rp.
car0 = Lq.out.optimize.car; for kk = 1:size(cs, 1), car0 = setNested(car0, cs{kk, 1}, cs{kk, 2}); end
[CC0, ~] = cornerConstraintsWindow(S, Lq.out.optimize.window, car0, cc); fn = fieldnames(CC0);
for kk = 1:numel(fn), car0.chassis.(fn{kk}) = CC0.(fn{kk}); end
end
