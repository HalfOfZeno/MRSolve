function [P, per] = fsDynamicPoints(T, Tmin, Pmax, rules)
%FSDYNAMICPOINTS FS 2027 D 9.1.1 dynamic-event points with the maxima and factors taken from the scoring context
% (ctx.Pmax.dynamic, ctx.rules), not from code. Same expression, same operation order as scoring/fsScore2027.m, so with the
% same Pmax the result is bit-identical to fsScore2027(T, Tmin, Pmax) (test_fsScoreCar checks this).
%   SCORE = (Pmax - Pmin) * ((Tmax - Tteam) / (Tmax - Tmin))^2 + Pmin,  Tteam capped at Tmax (floor at Pmin),
%   Tmax = TmaxFactor .* Tmin, Pmin = PminFraction .* Pmax. NOT capped at Pmax below Tmin (see fsScoreCar).
%   T, Tmin : s, [accel skidpad autocross endurance] (T may be n x 4)
%   Pmax    : 1 x 4 points, per-event maxima of the context (event handbook)
%   rules   : ctx.rules (.TmaxFactor, .PminFraction, each 1 x 4)
%   P       : n x 1 total points; per : n x 4 per-event points
f = rules.TmaxFactor; pmin = rules.PminFraction .* Pmax;
T = reshape(T, [], 4); Tmin = reshape(Tmin, 1, 4); Tmax = f .* Tmin;
Tc = min(T, Tmax);
per = (Pmax - pmin) .* ((Tmax - Tc) ./ (Tmax - Tmin)).^2 + pmin;
P = sum(per, 2);
end
