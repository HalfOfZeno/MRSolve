function [P, per] = fsScore2027(T, Tmin, Pmax)
%FSSCORE2027 Formula Student Rules 2027 dynamic points from event times (D 9.1.1, Table 1, Table 9), 3 Nov 2026.
%   [P, per] = fsScore2027(T, Tmin)          Pmax = FS 2027 Table 1 [50 50 100 250]
%   [P, per] = fsScore2027(T, Tmin, Pmax)    Pmax = the event handbook's maxima (e.g. FS Alpe Adria 2026: [75 75 100 325])
%   SCORE = (Pmax - Pmin) * ((Tmax - Tteam) / (Tmax - Tmin))^2 + Pmin,  Tteam capped at Tmax
%   T, Tmin : [accel skidpad autocross endurance] s (SimSuite order, robustPoints info.times), T may be n x 4.
%             Endurance: lap or run time (the score uses only the ratio to Tmin).
%   Pmax    : optional 1 x 4 points, per-event maxima. Competitions set their own maxima in the event handbook; Tmax and
%             Pmin keep the D 9.1.1 factors either way (Pmin = PminFraction x the event's Pmax; FSAA 2026 Endurance:
%             Pmin = 0.1 x 325 = 32.5, confirmed from its published results).
%            Pmax(T1)  Tmax       Pmin
%   Accel     50       1.7 Tmin   0.05 Pmax
%   Skidpad   50       1.35 Tmin  0.05 Pmax
%   Autocross 100      1.4 Tmin   0.1 Pmax
%   Endurance 250      1.5 Tmin   0.1 Pmax
%   Efficiency (D 9.4) is scored separately (needs fuel mass): fsEfficiency2027.
% Below Tmin the formula is left UNCAPPED (score > Pmax) so an optimiser still sees gains beyond the benchmark; A 1.2.8
% caps the official score at Pmax - use min(per, Pmax) for a competition prediction.
% Without the third input the result is bit-identical to the 2-input version of 3 Nov 2026.
if nargin < 3 || isempty(Pmax), Pmax = [50 50 100 250]; end
if ~isnumeric(Pmax) || numel(Pmax) ~= 4 || any(~isfinite(Pmax(:))) || any(Pmax(:) <= 0)
    error('fsScore2027:Pmax', 'Pmax must be 4 positive finite per-event maxima [accel skidpad autocross endurance] (points).');
end
Pmax = reshape(Pmax, 1, 4);
f = [1.7 1.35 1.4 1.5]; pmin = [0.05 0.05 0.1 0.1] .* Pmax;
T = reshape(T, [], 4); Tmin = reshape(Tmin, 1, 4); Tmax = f .* Tmin;
Tc = min(T, Tmax);
per = (Pmax - pmin) .* ((Tmax - Tc) ./ (Tmax - Tmin)).^2 + pmin;
P = sum(per, 2);
end
