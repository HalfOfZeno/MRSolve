function [P, per] = fsDynamicPoints(T, Tmin, rules)
%FSDYNAMICPOINTS FS 2027 D 9.1.1 dynamic-event points with the constants taken from the scoring context (ctx.rules),
% not from code. Same expression, same operation order as rules/fsScore2027.m, so with the FS 2027 constants the result
% is bit-identical to fsScore2027 (test_fsScoreCar checks this).
%   SCORE = (Pmax - Pmin) * ((Tmax - Tteam) / (Tmax - Tmin))^2 + Pmin,  Tteam capped at Tmax (floor at Pmin),
%   Tmax = TmaxFactor .* Tmin, Pmin = PminFraction .* Pmax. NOT capped at Pmax below Tmin (see fsScoreCar).
%   T, Tmin : s, [accel skidpad autocross endurance] (T may be n x 4)
%   rules   : ctx.rules (.Pmax, .TmaxFactor, .PminFraction, each 1 x 4)
%   P       : n x 1 total points; per : n x 4 per-event points
Pmax = rules.Pmax; f = rules.TmaxFactor; pmin = rules.PminFraction .* Pmax;
T = reshape(T, [], 4); Tmin = reshape(Tmin, 1, 4); Tmax = f .* Tmin;
Tc = min(T, Tmax);
per = (Pmax - pmin) .* ((Tmax - Tc) ./ (Tmax - Tmin)).^2 + pmin;
P = sum(per, 2);
end
