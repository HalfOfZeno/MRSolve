function tp = tire_params_default()
%TIRE_PARAMS_DEFAULT Placeholder Pacejka "Magic Formula" coefficients.
%
% FSAE teams almost always run Hoosier 20.5x7.0-13 (R20/R25B/R35B/LC0)
% tires and fit Pacejka coefficients from Formula SAE Tire Test
% Consortium (TTC) data. That raw TTC data is confidential/NDA'd and its
% axes are legally required to be de-identified in any public work
% (see FSAE TTC terms), so it CANNOT be reproduced here.
%
% The coefficients below are generic, representative Magic-Formula-96
% style values for a small, high-grip slick (peak mu ~1.4-1.6 in the
% TTC's low-load, high-camber sweet spot, falling off with load per the
% classic FSAE tire "load sensitivity" curve). They exist so the whole
% pipeline (GGV -> apex speed -> lap sim) is runnable end-to-end today.
%
% ACTION ITEM FOR THE TEAM: replace mu*/B/C/E below with coefficients
% fitted to your own TTC (or Hoosier-supplied) data using
% tools/fit_pacejka.m-style regression once you have access to it.

tp = struct();
tp.model = 'linear';   % the pre-Phase-2 model; the suite default is tire_params_mf52.m

tp.Fz0   = 1100;    % N, nominal/reference vertical load used for the fit

% --- Lateral (cornering) ---
tp.muy0      = 1.55;   % peak lateral friction coefficient at Fz0
tp.muy_sens  = 0.55;   % fractional drop in muy per unit of (Fz/Fz0 - 1) [load sensitivity]
tp.By        = 9.5;    % stiffness factor
tp.Cy        = 1.30;   % shape factor
tp.Ey        = -0.6;   % curvature factor

% --- Longitudinal (accel/braking) ---
tp.mux0      = 1.65;   % peak longitudinal friction coefficient at Fz0
tp.mux_sens  = 0.50;   % load sensitivity (same form as lateral)
tp.Bx        = 11.0;
tp.Cx        = 1.55;
tp.Ex        = -0.4;

% Combined-slip (friction ellipse) exponent. 2 = classic ellipse.
tp.ellipse_exp = 2;

% --- Camber sensitivity (added 2026-09-23, gap 4 of the 5-item ---
% --- completeness menu) ---
% Fractional change of LATERAL peak mu per degree of camber leaning
% TOWARD the turn centre, muy_eff = muy*(1 + camber_stiffness_per_deg*c)
% with c signed and capped at camber_optimum_deg (tire_peak_forces.m);
% each wheel's c comes from static camber and body roll
% (tires/camber_toward_turn.m, vehicle_params_default.m). 0.020 (2%/deg) is
% a generic, representative placeholder in the range commonly cited for
% small-diameter FSAE slicks in their typical -1 to -3 deg static-camber
% operating window -- NOT fitted to this team's actual TTC data any more
% than tp.muy0/muy_sens above are. Replace with a real coefficient fit
% once you have a camber sweep from TTC data.
tp.camber_stiffness_per_deg = 0.020;
tp.camber_optimum_deg       = 3.0;    % PLACEHOLDER: lean toward the turn beyond which the gain stops growing

end
