function cd = aeroCoolingDefaults(o)
%AEROCOOLINGDEFAULTS One radiator + duct for aeroCoolingDuct / aeroCoolingDesign (21 Nov 2026). Labelled inputs:
%   core (louvered fin, flat tube, single row; typical automotive / motorsport aluminium core: ASSUMPTION within the
%         Chang & Wang data range): Fp 1.4 mm (18 fins per inch), Lp 1.2 mm, louver angle 27 deg, fin height Fl 8 mm,
%         core depth Fd 32 mm, louver length Ll 6.5 mm, tube outer thickness Dm 2.0 mm, fin 0.1 mm, tube wall 0.3 mm
%   W, H  face width / height, m (design variables; default 0.30 x 0.25, the bodywork r0 placeholder)
%   lean_deg 35   core lean back (bodywork r0 placeholder)
%   Tamb_K 318.15 Dubai design ambient 45 C (lead's 40-45 C)
%   Tw_K   373.15 coolant into the radiator 100 C: ASSUMPTION (CBR600RR-class engines run 85-105 C; plain water,
%                 T 7.2.1, pressurised cap)
%   mw     0.65 kg/s coolant flow (about 40 L/min, engine-driven pump at endurance rpm): ASSUMPTION
%   duct   Cp0in 0.85, Kd 0.5, Kex 0.05, Cpex -0.2 (see aeroCoolingDuct); Ain / Aex design variables
%   fan    off (dp0 0); a 255 mm puller (about 250 Pa shut-off, 0.40 m^3/s free) is reserve, not sizing
%   mass   aluminium 2700, water 965 kg/m^3; two end tanks 1.5 mm aluminium, 50 x 40 mm section; fixed share of the
%          'Radiator + cooling' mass row (pump, hoses, engine-side water, catch can) mFixed 3.4 kg: ASSUMPTION
if nargin < 1, o = struct(); end
core = struct('Fp', 1.4e-3, 'Lp', 1.2e-3, 'th_deg', 27, 'Fl', 8.0e-3, 'Fd', 0.032, 'Ll', 6.5e-3, 'Dm', 2.0e-3, 'df', 0.1e-3, 'tw', 0.3e-3, ...
    'W', 0.30, 'H', 0.25);
cd = struct('core', core, 'lean_deg', 35, 'Tamb_K', 318.15, 'Tw_K', 373.15, 'mw_kgps', 0.65, 'Ain_m2', 0.0375, 'Aex_m2', 0.0481, ...
    'Cp0in', 0.85, 'Kd', 0.5, 'Kex', 0.05, 'Cpex', -0.2, 'fan', struct('dp0_Pa', 0, 'Q0_m3ps', 0.40), 'mFixed_kg', 3.4);
f = fieldnames(o);
for k = 1:numel(f)
    if strcmp(f{k}, 'core'), g = fieldnames(o.core); for i = 1:numel(g), cd.core.(g{i}) = o.core.(g{i}); end
    else, cd.(f{k}) = o.(f{k}); end
end
end
