function [P, per] = fsScore2027(T, Tmin)
%FSSCORE2027 Formula Student Rules 2027 dynamic points from event times (D 9.1.1, Table 1, Table 9), 3 Nov 2026.
%   SCORE = (Pmax - Pmin) * ((Tmax - Tteam) / (Tmax - Tmin))^2 + Pmin,  Tteam capped at Tmax
%   T, Tmin : [accel skidpad autocross endurance] (SimSuite order, robustPoints info.times), T may be n x 4
%   (robustPoints info.times). Endurance: lap or run time (the score uses only the ratio to Tmin).
%            Pmax   Tmax       Pmin
%   Accel     50    1.7 Tmin   0.05 Pmax
%   Skidpad   50    1.35 Tmin  0.05 Pmax
%   Autocross 100   1.4 Tmin   0.1 Pmax
%   Endurance 250   1.5 Tmin   0.1 Pmax
%   Efficiency (75, D 9.4) is scored separately (needs fuel mass), see the SimSuite efficiency model.
% Below Tmin the formula is left UNCAPPED (score > Pmax) so an optimiser still sees gains beyond the benchmark; A 1.2.8
% caps the official score at Pmax - use min(per, Pmax) for a competition prediction.
Pmax = [50 50 100 250]; f = [1.7 1.35 1.4 1.5]; pmin = [0.05 0.05 0.1 0.1] .* Pmax;
T = reshape(T, [], 4); Tmin = reshape(Tmin, 1, 4); Tmax = f .* Tmin;
Tc = min(T, Tmax);
per = (Pmax - pmin) .* ((Tmax - Tc) ./ (Tmax - Tmin)).^2 + pmin;
P = sum(per, 2);
end
