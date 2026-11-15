function [cop, src] = scoringCop(car, sc)
%SCORINGCOP The aero balance (CoP front share) a scoring context gives a scored car in the 'full' aero configuration
% (15 Nov 2026, deviation ledger L-S5-aeroCop).
%
%   [cop, src] = scoringCop(car, sc)     sc = ctx.scoringCar
%   cop  front share of downforce passed to aeroConfig(car, 'full', struct('cop', cop)); [] = aeroConfig's default
%        (the car's static front weight fraction)
%   src  'staticWeight' | 'car'
%
% sc.aeroCop (absent = 'staticWeight', every context built before 15 Nov 2026):
%   'staticWeight'  CoP = the car's static front weight fraction - the neutral, speed-independent balance (Milliken
%                   ch. 15). The mr005Score convention, kept for the legacy chain (bit-for-bit) and FS2027_ctx_v2.
%                   It makes the scorer BLIND to aero balance (dP/dCoP = 0) and moves the balance with every weight
%                   change, so weight-distribution sensitivities carry an aero-balance shift with them.
%   'car'           CoP = car.aero.CoP_front_frac: the car's own (designed) aero balance, a design variable like any
%                   other (FS2027_ctx_v2b onwards). A car without a finite value falls back to 'staticWeight'.
% Analogy: 'staticWeight' grades every car as if its wings were always perfectly trimmed to its weight; 'car' grades
% the wings it actually has.
mode = 'staticWeight';
if isstruct(sc) && isfield(sc, 'aeroCop'), mode = char(sc.aeroCop); end
switch mode
    case 'staticWeight'
        cop = []; src = 'staticWeight';
    case 'car'
        cop = []; src = 'staticWeight';
        if isfield(car, 'aero') && isfield(car.aero, 'CoP_front_frac') && isscalar(car.aero.CoP_front_frac) && ...
                isfinite(car.aero.CoP_front_frac)
            cop = car.aero.CoP_front_frac; src = 'car';
        end
    otherwise
        error('scoringCop:mode', 'ctx.scoringCar.aeroCop must be ''staticWeight'' or ''car'' (got ''%s'').', mode);
end
end
