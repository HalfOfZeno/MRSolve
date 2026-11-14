function B = tirePhysicalBox(tp0)
%TIREPHYSICALBOX The uncertainty box of the team's Hoosier 20.0x7.5-13 R35B
% in PHYSICAL terms, with the source of every bound (8 Nov 2026). No TTC data
% exist for this tyre: each range below says where it comes from, and the
% judgement ones are flagged - they are what a tyre test should replace.
%
% CONTRACT
%   B = tirePhysicalBox()          box about tire_params_prior()'s physical values
%   B = tirePhysicalBox(tp0)       box about tp0's (the nominal of every row is tirePhysicalParams(tp0))
%   B.names (1 x n cellstr), B.lo, B.hi, B.nominal (1 x n), B.unit, B.source (cellstr), B.basis ('physical' |
%   'pressure'), B.pressure (the setup-pressure row: nominal / range / source)
% ROWS (physical: tireFromPhysical.m field names; pressure: MF 6.1 coefficients, active only when the setup pressure
% differs from the nominal - tireForces.m, tirePressureIncrement.m)
if nargin < 1 || isempty(tp0), tp0 = tire_params_prior(); end
p = tirePhysicalParams(tp0);
rows = {
 'muY',         p.muY * [0.85 1.08], p.muY, '-', ...
   'JUDGEMENT (team prior, tire_params_prior.m lambdaMu box): asphalt not belt (TTC peaks run 35-40 % above a course), temperature, pressure, batch'
 'loadSensY',   [-0.24 -0.15], p.loadSensY, '-', ...
   'PRIOR + PHYSICS: Guiggiani 2014 eq 2.86 (a1 < 0); the upper magnitude keeps the peak force rising to the 2500 N envelope (mu Fz monotone needs pDy2 >= -pDy1/4)'
 'Calpha',      p.Calpha * [0.75 1.25], p.Calpha, 'N/rad', ...
   'JUDGEMENT (prior pKy1scale): ~0.43 N/N/deg at Fz0 for the slick class; Genta 1997 sec 2.6: road radials 0.15/deg - a racing slick is ~3x stiffer'
 'FzSat',       p.FzSat * [0.7 1.3], p.FzSat, 'N', ...
   'JUDGEMENT: the load where C_alpha(Fz) flattens (Guiggiani eq 2.87 a4; Genta 1997 Fig 2.32 two-line approximation) - no FS data'
 'aRatio',      [0.62 1.0], p.aRatio, '-', ...
   'PHYSICS: <= 1 = the brush full-sliding angle atan(3 mu Fz / C_alpha) (Guiggiani eq 10.94; mu_kinetic <= mu_static peaks earlier); lower bound = MF admissibility (E > -(1 + C^2/2), Guiggiani sec 2.10) holds for ~90 % of the box'
 'slideY',      [0.70 0.85], p.slideY, '-', ...
   'JUDGEMENT + ADMISSIBILITY: y_a/D ~ mu_kinetic/mu_static of the brush model (Guiggiani eq 10.85-10.87); prior C = 1.40 -> 0.81; above ~0.85 an MF curve cannot peak as early as the nominal aRatio (E < -(1 + C^2/2)) - a flat post-peak needs a late peak'
 'CgammaPerFz', [1.2 4.6], p.CgammaPerFz, '1/rad', ...
   'TEXT + PRIOR: low = Genta 1997 sec 2.6 bias-ply average 0.021/deg (Hoosier FS slicks are bias-ply); high = the team prior (4.5/rad); Guiggiani sec 10.4: Fz/C_gamma ~ 1 for motorcycle tyres'
 'camberOptimum_deg', [2.5 5.0], p.camberOptimum_deg, 'deg', ...
   'JUDGEMENT (the prior pDy3 box 12-24 rad^-2 at the nominal camber thrust maps to 2.6-5.3 deg; ''optimum lean ~3 deg'' in tire_params_prior.m); > 1.5 deg keeps 3 deg of lean beneficial (tireModelChecks)'
 'sigmaY',      [0.13 0.42], p.sigmaY, 'm', ...
   'PHYSICS + PRIOR: low = brush s_y = 4a (Guiggiani eq 10.116 with its eq 10.43 data) with a = A/(2 b), A = Fz/p (contact pressure ~ inflation, Heissing sec 2.2.1) at 1000 N, 12 psi, b = 0.18 m; high = prior 0.30 x 1.4; Heissing sec 3.9: passenger 0.2-0.7 m'
 'CkappaPerFz', p.CkappaPerFz * [0.75 1.25], p.CkappaPerFz, '-', ...
   'JUDGEMENT (prior pKx1scale)'
 'kRatio',      [0.62 1.0], p.kRatio, '-', ...
   'PHYSICS: kappa_peak / brush full-sliding slip 3 mu_x Fz / C_kappa (Guiggiani eq 10.94 with C_sigma = C_kappa, eq 10.68); gives kappa_peak ~0.09-0.26 across the box; FS TC studies use ~0.08 (Biswas & Yadav 2021)'
};
prow = {
 'ppy1', [-2 1], 0, '-', ...
   'PHYSICS BOUNDS: d ln C_alpha / d ln p; -2 = tread-limited brush (C ~ a^2 b, Guiggiani eq 10.79, a ~ 1/p at fixed width), +1 = carcass-limited membrane (c_y ~ p); Heissing Fig 3-420: the sign changes with load. MF 6.1 ppy1 (Besselink et al. 2010)'
 'ppy3', [-0.2 0.2], 0, '-', ...
   'PLACEHOLDER (no source): mu_y vs pressure; Smith Tune to Win ch 2 p 20: modern slicks need the design pressure for their tread profile. The first thing a two-pressure skidpad test should fix'
 'pfz1', [0 1], 0, '-', ...
   'PHYSICS BOUNDS: tyre radial rate vs pressure, 0 = all structural, 1 = all pneumatic (MF 6.1 cz = cz0 (1 + pfz1 dpi))'
};
B.names = [rows(:, 1)', prow(:, 1)'];
B.lo = [cellfun(@(r) r(1), rows(:, 2))', cellfun(@(r) r(1), prow(:, 2))'];
B.hi = [cellfun(@(r) r(2), rows(:, 2))', cellfun(@(r) r(2), prow(:, 2))'];
B.nominal = [cell2mat(rows(:, 3))', cell2mat(prow(:, 3))'];
B.nominal = min(max(B.nominal, B.lo), B.hi);
B.unit = [rows(:, 4)', prow(:, 4)'];
B.source = [rows(:, 5)', prow(:, 5)'];
B.basis = [repmat({'physical'}, 1, size(rows, 1)), repmat({'pressure'}, 1, size(prow, 1))];
B.pressure = struct('nominal_kPa', getfield_or(tp0, 'pressureNominal_kPa', 82.7), 'range_kPa', [69 97], ...
    'source', ['SETUP VARIABLE (hot pressure). Nominal 12 psi = the prior''s basis (tire_params_prior.m); 10-14 psi range: ' ...
               'a Hoosier 16x7.5-10 FS slick was run at 0.7 bar (10 psi) in a PoliTo track test (webthesis.biblio.polito.it/34676) - confirm against Hoosier''s ' ...
               'recommendation for the R35B']);
end
