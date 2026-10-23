function bench = benchFromCar(car, margin)
%BENCHFROMCAR A competition benchmark built from a reference car's own times
% (24 Oct 2026): the "fastest team" is this car with every event time
% scaled by `margin` (default 0.97 = a rival 3 % quicker). Points scored
% against it are RELATIVE - good for ranking designs and for the shape of a
% sensitivity, meaningless as an absolute score. Pass real event results
% (bench.<event>.Tmin) when the team has them.
if nargin < 2 || isempty(margin), margin = 0.97; end
a = runAllEvents(car);
bench.accel.Tmin     = margin * a.accel.res.lap_time;
bench.skidpad.Tmin   = margin * a.skidpad.res.lap_time;
bench.autocross.Tmin = margin * a.autocross.res.lap_time;
bench.endurance.Tmin = margin * a.endurance.total_time_s;
bench.source = sprintf('benchFromCar: reference car x %.2f', margin);
end
