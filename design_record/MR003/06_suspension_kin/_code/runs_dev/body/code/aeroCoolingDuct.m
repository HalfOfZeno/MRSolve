function r = aeroCoolingDuct(V, cd)
%AEROCOOLINGDUCT Ram-air radiator duct at flight speed V: mass flow, heat rejection, cooling drag (21 Nov 2026).
%
%   r = aeroCoolingDuct(V, cd)     V m/s (scalar), cd from aeroCoolingDefaults (one radiator and its duct)
% Total-pressure balance from the inlet to the exit (Katz, "Race Car Aerodynamics", cooling chapter; Hucho,
% "Aerodynamics of Road Vehicles", cooling-air flow):
%   Cp0_in q  -  K_d rho (V_in - V_f)^2 / 2  -  dP_core(V_f)  -  K_ex rho_e V_ex^2 / 2  =  Cp_ex q  +  rho_e V_ex^2 / 2
%   Cp0_in   total-pressure recovery at the inlet (wake of the front wheel / body)       [ASSUMPTION 0.85]
%   K_d      inlet-diffuser loss as a fraction of the sudden-expansion (Borda-Carnot) loss [ASSUMPTION 0.5]
%   K_ex     exit-nozzle loss                                                            [ASSUMPTION 0.05]
%   Cp_ex    static pressure at the exit (rear / top of the sidepod)                     [ASSUMPTION -0.2]
%   rho_e    exit density of the heated air (T_out from the core): the Meredith effect is kept
% Cooling (momentum) drag, the lead's definition: D = mdot (V - V_ex)   ->   CdA = D / (rho V^2 / 2)
% Optional fan in series (cd.fan.dp0_Pa, .Q0_m3ps: linear fan curve dp = dp0 (1 - Qv/Q0)); off when dp0 = 0.
cr = cd.core; rho = 101325 / (287.05 * cd.Tamb_K); q = 0.5 * rho * V^2; Ac = cr.W * cr.H;
fan = getfield_or(cd, 'fan', struct('dp0_Pa', 0, 'Q0_m3ps', 1));
    function [res, s] = bal(Vf)
        m = rho * Vf * Ac; Vin = m / (rho * cd.Ain_m2);
        s = aeroCoolingCore(Vf, cr, cd.Tamb_K, cd.Tw_K, cd.mw_kgps);
        rhoe = rho * cd.Tamb_K / s.Tout_K; Vex = m / (rhoe * cd.Aex_m2);
        dpf = fan.dp0_Pa * max(1 - Vf * Ac / fan.Q0_m3ps, 0);
        res = cd.Cp0in * q + dpf - cd.Kd * 0.5 * rho * max(Vin - Vf, 0)^2 - s.dP - cd.Kex * 0.5 * rhoe * Vex^2 - cd.Cpex * q - 0.5 * rhoe * Vex^2;
        s.Vex = Vex; s.Vin = Vin; s.m = m;
    end
lo = 1e-3; hi = max(V, 0.5) * 1.5 + 5;
if bal(lo) <= 0, Vf = lo; else, Vf = fzero(@(v) bal(v), [lo hi]); end
[~, s] = bal(Vf);
D = s.m * (V - s.Vex);
r = struct('V', V, 'Vf', Vf, 'mdot', s.m, 'Q', s.Q, 'eps', s.eps, 'dPcore', s.dP, 'Vin', s.Vin, 'Vex', s.Vex, 'D', D, ...
    'CdA', D / max(q, 1e-9), 'Tout_K', s.Tout_K);
end
