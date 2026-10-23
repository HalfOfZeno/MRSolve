function [p_man, mdot_actual, mdot_choked] = restrictor_model(rpm, ep)
%RESTRICTOR_MODEL Quasi-steady plenum-pressure equilibrium for the FSAE
% mandatory single circular intake restrictor (REBUILT 2026-09-24 -- see
% THEORY_AND_DESIGN_GUIDE.md sec.8.1 for the full derivation and the
% before/after comparison against the old min(1, supply/demand) model).
%
%   [p_man, mdot_actual, mdot_choked] = restrictor_model(rpm, ep)
%
%   p_man       : intake manifold (plenum) pressure at equilibrium [Pa]
%   mdot_actual : air mass flow actually delivered at that equilibrium [kg/s]
%   mdot_choked : the fixed CHOKED (Mach-1 throat) flow ceiling [kg/s] --
%                 constant with RPM, useful as a diagnostic/reference
%                 (this is exactly the old model's "mdot_max").
%
% Governing rules: IC.2.4.1 (single circular restrictor, all airflow
% through it), IC.2.4.2.a (NA sequence: throttle body -> restrictor ->
% engine), IC.2.4.3.a/.b (diameter caps), IC.2.4.5 (fixed, non-movable
% throat -- matches this model's single fixed-geometry venturi).
%
% PHYSICS: models the restrictor as a converging-diverging venturi.
% Isentropic flow from ambient stagnation (p0, T0) accelerates through
% the throat; a diffuser downstream recovers a fraction `ep.eta_rec` of
% the throat's dynamic head back into the manifold:
%
%   p_throat = p0 - (p0 - p_man) / (1 - eta_rec)
%
% (the throat is always the lowest-pressure point in the venturi -- its
% drop from p0 is the MANIFOLD drop scaled UP by 1/(1-eta_rec), since the
% diffuser recovers a fraction eta_rec of that throat drop back into the
% manifold on the way out. eta_rec=0 means none recovered -- the manifold
% sees the raw throat static pressure, p_man==p_throat; eta_rec->1 means
% almost-full recovery -- a small manifold drop can correspond to a large,
% even sonic, throat drop. FIXED 2026-09-24: an earlier version of this
% formula, p_throat = p0-(1-eta_rec)*(p0-p_man), had this inverted -- it
% made the throat LESS restricted than the manifold, which is impossible
% for a converging-diverging venturi, and caused Test 3's beta=1 sanity
% check to fail by ~24%% at low RPM instead of the expected <2%%.) Given
% p_throat/p0, the standard isentropic-nozzle mass-flow
% relation gives the SUPPLY the restrictor can pass (Cd = ep.restrictor_Cd,
% throat area A from ep.restrictor_d_mm), capped once the throat reaches
% Mach 1 (the classic CHOKED-flow ceiling, independent of anything
% further downstream):
%
%   pr_crit = (2/(gamma+1))^(gamma/(gamma-1))            (~0.528, gamma=1.4)
%   if p_throat/p0 <= pr_crit:   supply = mdot_choked (fixed)
%   else:                        supply = Cd*A*p0/sqrt(R*T0) *
%                                   sqrt(2*gamma/(gamma-1) * (pr^(2/gamma) - pr^((gamma+1)/gamma)))
%
% `ep.pulse_factor` derates this STEADY-flow supply for the pulsating
% 4-cylinder intake (a small plenum uses less of its nominal steady
% capacity than a large one).
%
% DEMAND at manifold pressure p_man scales with plenum density
% (~p_man, at fixed T0), and its RPM-shape comes from the unrestricted
% torque curve's own implied indicated air requirement (not a flat VE):
%
%   T_ind_stock(RPM)  = T_unrestricted(RPM) + T_fric(RPM)     (engine_friction_torque.m)
%   mdot_demand_stock(RPM) = ep.beta * P_ind_stock(RPM)_kW * (ep.isfc_kg_per_kWh/3600) * ep.afr
%   demand(RPM, p_man) = mdot_demand_stock(RPM) * (p_man/p0)
%
% (`ep.beta` is the team's OWN intake/exhaust breathing relative to the
% stock system the unrestricted curve was measured with -- see
% engine_params_default.m and engine/fit_restrictor_params.m).
%
% EQUILIBRIUM: for each RPM, p_man is the root of
%   ep.pulse_factor * supply(p_man) - demand(RPM, p_man) = 0
% found via `fzero` bracketed in [0.2*p0, p0), matching the physical
% expectation that a fixed proportioning of demand vs. supply exists
% for any positive engine air demand. A rare, very-high-RPM/very-high-
% beta edge case (demand exceeds even the choked ceiling all the way
% down to the 0.2*p0 floor) is handled analytically below rather than
% left to fzero's bracket failure.
%
% See engine_torque_restricted.m for how this equilibrium becomes a
% torque curve (T_ind scaled by the achieved air ratio, minus friction,
% minus the extra pumping work of breathing against a below-ambient
% manifold).
%
% Legacy behavior (the old flat min(1, mdot_max/mdot_demand) model) is
% NOT computed here -- see engine_torque_restricted.m's
% `ep.legacy_restrictor_model` branch, which reproduces it verbatim.

gamma = 1.4;
R_air = 287; % J/(kg*K)

p0 = ep.ambient_P0_Pa;
T0 = ep.ambient_T0_K;
d = ep.restrictor_d_mm / 1000;     % m
A = pi/4 * d^2;                     % m^2

if ep.eta_rec >= 1
    error('restrictor_model:etaRecInvalid', ...
        ['ep.eta_rec (%.4f) must be < 1: eta_rec=1 (perfect recovery) implies infinite ' ...
         'throat pressure drop for any nonzero flow (see restrictor_supply below).'], ep.eta_rec);
end

pr_crit = (2/(gamma+1))^(gamma/(gamma-1));
choke_fn = (2/(gamma+1))^((gamma+1)/(2*(gamma-1)));
mdot_choked = ep.restrictor_Cd * A * p0 * sqrt(gamma/(R_air*T0)) * choke_fn;
mdot_choked = mdot_choked * ones(size(rpm));

% ---- Demand shape, from the unrestricted curve's own implied air need ----
T_unrest = cbr600rr_torque_unrestricted(rpm, ep);
T_fric   = engine_friction_torque(rpm, ep);
T_ind_stock = T_unrest + T_fric;
omega = rpm .* 2*pi/60;
P_ind_stock_kW = T_ind_stock .* omega / 1000;
mdot_demand_stock = ep.beta .* P_ind_stock_kW .* (ep.isfc_kg_per_kWh/3600) .* ep.afr; % kg/s at p_man=p0

n = numel(rpm);
p_man = zeros(size(rpm));
mdot_actual = zeros(size(rpm));

for k = 1:n
    d0 = mdot_demand_stock(k);
    if ~isfinite(d0) || d0 <= 0
        p_man(k) = p0;
        mdot_actual(k) = 0;
        continue
    end
    residual = @(pm) ep.pulse_factor .* restrictor_supply(pm, p0, T0, A, ep.restrictor_Cd, ...
                                                           ep.eta_rec, gamma, R_air, pr_crit, choke_fn) ...
                      - d0 .* (pm./p0);
    r_hi = residual(0.99999*p0);
    if r_hi >= 0
        % Supply already exceeds (or matches) demand at a barely-restricted
        % manifold -- equilibrium is right at p0 (negligible restriction).
        p_man(k) = p0;
    else
        r_lo = residual(0.2*p0);
        if r_lo < 0
            % Demand still exceeds supply even at the 0.2*p0 floor: the
            % true equilibrium is deep in the CHOKED regime, below that
            % floor. Past the choke point, supply is fixed at
            % pulse_factor*mdot_choked regardless of how low p_man goes,
            % and demand is exactly linear in p_man -- solve directly:
            p_man(k) = ep.pulse_factor * mdot_choked(k) * p0 / d0;
        else
            p_man(k) = fzero(residual, [0.2*p0, 0.99999*p0]);
        end
    end
    mdot_actual(k) = d0 * (p_man(k)/p0);
end

end

function mdot = restrictor_supply(p_man, p0, T0, A, Cd, eta_rec, gamma, R_air, pr_crit, choke_fn)
%RESTRICTOR_SUPPLY Isentropic venturi mass flow [kg/s] for a given
% manifold pressure p_man, with diffuser recovery eta_rec and a hard
% choked-flow (Mach-1 throat) cap. Local helper, called only from
% restrictor_model.m's per-RPM equilibrium solve above.
p_throat = p0 - (p0 - p_man) / (1 - eta_rec);
pr = p_throat / p0;
if pr <= pr_crit
    mdot = Cd * A * p0 * sqrt(gamma/(R_air*T0)) * choke_fn;
else
    mdot = Cd * A * p0 / sqrt(R_air*T0) * ...
           sqrt( 2*gamma/(gamma-1) * (pr.^(2/gamma) - pr.^((gamma+1)/gamma)) );
end
end
