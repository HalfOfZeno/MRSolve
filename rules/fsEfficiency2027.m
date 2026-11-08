function [P, EF] = fsEfficiency2027(T_s, E_kg, EFmin, Pmax)
%FSEFFICIENCY2027 FS Rules 2027 D 9.4 Efficiency points, 3 Nov 2026.
%   [P, EF] = fsEfficiency2027(T_s, E_kg, EFmin)         Pmax = 75 (FS 2027 Table 1)
%   [P, EF] = fsEfficiency2027(T_s, E_kg, EFmin, Pmax)   Pmax = the event handbook's maximum (FS Alpe Adria 2026: 100)
%   EF = T^2 * E   (T uncorrected elapsed Endurance driving time [s], E corrected used fuel mass [kg], CV)  [s^2 kg]
%   SCORE = Pmax ((EFmax - EF) / (EFmax - EFmin))^2,  EFmax = 2 EFmin, EF capped at EFmax.
% 98RON gasoline: correction factor 1 (the fuel-type correction is in the event handbook; set for E85 if used).
% Check against FSAA 2026 CV (Pmax 100, EFmin = 1451.587^2 x 1.939 kg, 98RON): CULS 1744.014 s / 2.095 kg -> 19.4 (published
% 19.4). Without the fourth input the result is bit-identical to the 3-input version of 3 Nov 2026.
if nargin < 4 || isempty(Pmax), Pmax = 75; end
if ~isnumeric(Pmax) || ~isscalar(Pmax) || ~isfinite(Pmax) || Pmax <= 0
    error('fsEfficiency2027:Pmax', 'Pmax must be a positive finite scalar (points).');
end
EF = T_s.^2 .* E_kg;
EFmax = 2 * EFmin;
P = Pmax * ((EFmax - min(EF, EFmax)) ./ (EFmax - EFmin)).^2;
end
