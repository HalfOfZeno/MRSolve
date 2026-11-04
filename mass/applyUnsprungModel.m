function [car, U] = applyUnsprungModel(car, opts)
%APPLYUNSPRUNGMODEL Put the built-up unsprung masses (mass/unsprungModel.m) into the car's component table - the four
% 'Wheel assembly' rows get the corner mass, CG height and spin inertia (Iyy) - and re-derive the totals, so the lap
% sim, the transient model and the mass layout all see them (4 Nov 2026, MR004).
%   [car, U] = applyUnsprungModel(car)          [car, U] = applyUnsprungModel(car, opts)   (opts -> unsprungModel)
if nargin < 2, opts = struct(); end
U = unsprungModel(car, opts);
C = car.mass.components; keys = {'FL', 'FR', 'RL', 'RR'};
for k = 1:4
    i = find(strcmpi({C.corner}, keys{k}));
    if isempty(i), continue, end
    i = i(1);
    C(i).mass_kg = U.corner(k).mass_kg; C(i).z_mm = U.corner(k).cgHeight_m * 1000; C(i).Iyy_kgm2 = U.corner(k).wheelInertia_kgm2;
    C(i).tag = 'MODEL';
end
car.mass.components = C; car.mass.useComponents = true;
if isfield(car.mass, 'fromComponents'), car.mass = rmfield(car.mass, 'fromComponents'); end
car = carRederiveTotals(car);
end
