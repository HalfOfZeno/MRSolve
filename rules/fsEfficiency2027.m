function [P, EF] = fsEfficiency2027(T_s, E_kg, EFmin)
%FSEFFICIENCY2027 FS Rules 2027 D 9.4 Efficiency points (75 max), 3 Nov 2026.
%   EF = T^2 * E   (T uncorrected elapsed Endurance driving time [s], E corrected used fuel mass [kg], CV)
%   SCORE = Pmax ((EFmax - EF) / (EFmax - EFmin))^2,  EFmax = 2 EFmin, EF capped at EFmax.
% 98RON gasoline: correction factor 1 (the fuel-type correction is in the event handbook; set for E85 if used).
EF = T_s.^2 .* E_kg;
EFmax = 2 * EFmin;
P = 75 * ((EFmax - min(EF, EFmax)) ./ (EFmax - EFmin)).^2;
end
