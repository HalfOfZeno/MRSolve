function car = aeroConfig(car, name, opts)
%AEROCONFIG One aero configuration object for the whole suite (2 Nov 2026,
% Gap Analysis item 2): the same solver path runs the car with no aero, a
% front wing only, or the full package, so a chassis decision can be judged
% across the aero the team may actually build.
%
%   car = aeroConfig(car, 'none' | 'front' | 'wings' | 'full')
%   car = aeroConfig(car, name, opts)
%     opts.full    struct ClA, CdA (m^2) of the full package (default: the
%                  car's own CL*A / CD*A - the MR001 designAero target)
%     opts.wings   struct ClA, CdA of front + rear wing without the undertray
%                  (needed by 'wings' when no map is supplied)
%     opts.cop     front downforce share for 'full' (default: the car's static
%                  front weight fraction = the neutral, speed-independent
%                  balance, Milliken ch. 15 / Katz - the CoP TARGET)
%     opts.CdA_body bare-car drag area (default 0.55 m^2, designAero's value)
%     opts.frontShare  share of the full package's ClA carried by the front
%                  wing alone (default 0.35; NCME 2026 sim: front wing ~76 % of
%                  the full-aero points gain, Gap Analysis item 2)
%     opts.LDfront L/D of a front wing in ground effect (default 4.5, Katz ch. 6)
%     opts.map     struct of ride-height maps by configuration (opts.map.full,
%                  opts.map.front, opts.map.wings), e.g. from aeroMapSelect
% A configuration with a MAP (opts.map.<name>, else car.aero.maps.<name>) runs on
% that map (16 Nov 2026, Handoffs/MR003_aero_MRSolve_map_interface_r0.md P1.1):
% the map stays enabled, opts.cop is ignored (the map owns the balance), the
% scalar pitch sensitivities are set to 0 (the map carries pitch through hF / hR,
% P1.3), and CL / CD / CoP_front_frac are set to the map's values at the static
% ride heights so constant-aero paths see the same car. Without a map: the
% levels below, as before ('none' never uses a map).
% The MASS rows are zeroed for the parts a configuration does not carry
% ('Front wing', 'Rear wing', and 'Undertray' by exact name, P1.4), so the CoM and
% the yaw inertia follow the configuration too.
% Teaching note: think of the configs as the cars the team could bring to
% competition; a frame that is only right for one of them is a bet.
if nargin < 3 || isempty(opts), opts = struct(); end
A = car.aero.A; nm = lower(name);
full = getfield_or(opts, 'full', struct('ClA', car.aero.CL * A, 'CdA', car.aero.CD * A));
CdAb = getfield_or(opts, 'CdA_body', 0.55);
fs = getfield_or(opts, 'frontShare', 0.35); LDf = getfield_or(opts, 'LDfront', 4.5);
mp = getfield_or(getfield_or(opts, 'map', struct()), nm, []);
if isempty(mp), mp = getfield_or(getfield_or(car.aero, 'maps', struct()), nm, []); end
if strcmp(nm, 'none'), mp = []; end
car.aero.map.enabled = false;                 % levels, not the (flat, placeholder) map
C = car.mass.components;
iF = find(strncmpi({C.name}, 'Front wing', 10), 1); iR = find(strncmpi({C.name}, 'Rear wing', 9), 1);
iU = find(strcmpi({C.name}, 'Undertray'), 1);
switch nm
    case 'none'
        ClA = 0; CdA = CdAb; cop = 0.5;
        if ~isempty(iF), C(iF).mass_kg = 0; end
        if ~isempty(iR), C(iR).mass_kg = 0; end
        if ~isempty(iU), C(iU).mass_kg = 0; end
    case 'front'
        ClA = fs * full.ClA; CdA = CdAb + ClA / LDf; cop = 1.0;       % front wing ahead of / at the front axle
        if ~isempty(iR), C(iR).mass_kg = 0; end
        if ~isempty(iU), C(iU).mass_kg = 0; end
    case 'wings'
        if ~isempty(iU), C(iU).mass_kg = 0; end
        if isempty(mp)
            w = getfield_or(opts, 'wings', []);
            if isempty(w), error('aeroConfig:wings', '''wings'' needs a map (opts.map.wings / car.aero.maps.wings) or opts.wings (ClA, CdA).'); end
            ClA = w.ClA; CdA = w.CdA; cop = getfield_or(opts, 'cop', 0.5);
        else
            ClA = 0; CdA = 0; cop = 0.5;      % overwritten from the map below
        end
    case 'full'
        ClA = full.ClA; CdA = full.CdA;
        cop = getfield_or(opts, 'cop', []);
        if isempty(cop)
            c2 = car; c2.mass.components = C; P = massProperties(c2); cop = P.frontFraction;
        end
    otherwise
        error('aeroConfig:name', 'unknown aero configuration "%s" (none | front | wings | full)', name);
end
car.mass.components = C;
if isfield(car.mass, 'fromComponents'), car.mass = rmfield(car.mass, 'fromComponents'); end
if ~isempty(mp)
    mp.enabled = true;
    mp.wheelbase_m = car.geometry.wheelbase_m;          % for the itemised drag moment (aeroMap)
    car.aero.map = mp;
    car.aero.pitch_sensitivity_CL_per_g = 0; car.aero.pitch_sensitivity_CD_per_g = 0;
    ap = car.aero; ap.cfdFactor = 1;                    % the RAW map at the static heights: cfdFactor and the
    if isfield(ap, 'rearWing'), ap = rmfield(ap, 'rearWing'); end   % wing-angle deltas are applied downstream
    [ClA, CdA, cop] = aeroMap(ap, getfield_or(car.aero, 'rideHeightFront_mm', 35), getfield_or(car.aero, 'rideHeightRear_mm', 45));
    car.aero.copSource = 'map';
end
car.aero.CL = ClA / A; car.aero.CD = CdA / A; car.aero.CoP_front_frac = cop;
car.aero.config = nm;
car = carRederiveTotals(car);
end
