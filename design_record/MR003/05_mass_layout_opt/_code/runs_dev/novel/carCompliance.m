function [cF, cR, src] = carCompliance(car)
%CARCOMPLIANCE SHADOW (runs/_dev/novel, 20 Nov 2026) of car/carCompliance.m for the novel-concepts study.
% Calls the tracked function (copied by nvInstall.m as carCompliance_nvOrig) and ADDS a designed compliance-steer term
% from car.novel, so the term survives the scoring convention complianceModel = 'rigid' (fsApplyScoringConventions):
%   car.novel.rearToePerFy_degPerN   deg of toe per N of OUTBOARD lateral force on a rear wheel (suite convention:
%                                    toe-out positive, so > 0 toes the LOADED (outer) rear wheel IN = stabilising)
%   car.novel.frontToePerFy_degPerN  the same at the front
% Theory: toe_i = toe_kin,i + K F_y,i (Heissing & Ersoy, Chassis Handbook sec 6.5.3.2 compliance matrix; Guiggiani,
% The Science of Vehicle Dynamics sec 6.18.2: an axle with compliance c behaves as C_eff = C / (1 + C c)).
% Without car.novel the output equals the tracked function exactly.
[cF, cR, src] = carCompliance_nvOrig(car);
nv = getfield_or(car, 'novel', struct());
a = getfield_or(nv, 'rearToePerFy_degPerN', 0); b = getfield_or(nv, 'frontToePerFy_degPerN', 0);
if a ~= 0, cR.toePerFy = cR.toePerFy + a; src = [src ' + novel rear']; end
if b ~= 0, cF.toePerFy = cF.toePerFy + b; src = [src ' + novel front']; end
end
