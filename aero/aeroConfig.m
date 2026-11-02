function car = aeroConfig(car, name, opts)
%AEROCONFIG One aero configuration object for the whole suite (2 Nov 2026,
% Gap Analysis item 2): the same solver path runs the car with no aero, a
% front wing only, or the full package, so a chassis decision can be judged
% across the aero the team may actually build.
%
%   car = aeroConfig(car, 'none' | 'front' | 'full')
%   car = aeroConfig(car, name, opts)
%     opts.full    struct ClA, CdA (m^2) of the full package (default: the
%                  car's own CL*A / CD*A - the MR001 designAero target)
%     opts.cop     front downforce share for 'full' (default: the car's static
%                  front weight fraction = the neutral, speed-independent
%                  balance, Milliken ch. 15 / Katz - the CoP TARGET)
%     opts.CdA_body bare-car drag area (default 0.55 m^2, designAero's value)
%     opts.frontShare  share of the full package's ClA carried by the front
%                  wing alone (default 0.35; NCME 2026 sim: front wing ~76 % of
%                  the full-aero points gain, Gap Analysis item 2)
%     opts.LDfront L/D of a front wing in ground effect (default 4.5, Katz ch. 6)
% The wing MASS rows are zeroed for the wings a configuration does not
% carry, so the CoM and the yaw inertia follow the configuration too.
% Teaching note: think of the three configs as the three cars the team could
% bring to competition; a frame that is only right for one of them is a bet.
if nargin < 3 || isempty(opts), opts = struct(); end
A = car.aero.A;
full = getfield_or(opts, 'full', struct('ClA', car.aero.CL * A, 'CdA', car.aero.CD * A));
CdAb = getfield_or(opts, 'CdA_body', 0.55);
fs = getfield_or(opts, 'frontShare', 0.35); LDf = getfield_or(opts, 'LDfront', 4.5);
car.aero.map.enabled = false;                 % levels, not the (flat, placeholder) map
C = car.mass.components;
iF = find(strncmpi({C.name}, 'Front wing', 10), 1); iR = find(strncmpi({C.name}, 'Rear wing', 9), 1);
switch lower(name)
    case 'none'
        ClA = 0; CdA = CdAb; cop = 0.5;
        if ~isempty(iF), C(iF).mass_kg = 0; end
        if ~isempty(iR), C(iR).mass_kg = 0; end
    case 'front'
        ClA = fs * full.ClA; CdA = CdAb + ClA / LDf; cop = 1.0;       % front wing ahead of / at the front axle
        if ~isempty(iR), C(iR).mass_kg = 0; end
    case 'full'
        ClA = full.ClA; CdA = full.CdA;
        cop = getfield_or(opts, 'cop', []);
        if isempty(cop)
            c2 = car; c2.mass.components = C; P = massProperties(c2); cop = P.frontFraction;
        end
    otherwise
        error('aeroConfig:name', 'unknown aero configuration "%s" (none | front | full)', name);
end
car.mass.components = C;
if isfield(car.mass, 'fromComponents'), car.mass = rmfield(car.mass, 'fromComponents'); end
car.aero.CL = ClA / A; car.aero.CD = CdA / A; car.aero.CoP_front_frac = cop;
car.aero.config = lower(name);
car = carRederiveTotals(car);
end
