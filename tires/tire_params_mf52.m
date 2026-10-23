function tp = tire_params_mf52()
%TIRE_PARAMS_MF52 Representative Magic-Formula (MF 5.2-style) tyre model for
% an FSAE slick - the suite's DEFAULT tyre since Phase 2 (28 Sep 2026).
%
% WHAT IT IS: a Pacejka MF 5.2 parameter set (lateral, longitudinal,
% combined slip by the cosine-weighting method, camber, aligning moment,
% relaxation length) with coefficient MAGNITUDES typical of a 10-13 in FSAE
% racing slick, chosen so that every derived quantity is physically sane
% across the whole load range this car sees:
%   * peak mu falls smoothly with load (no saturation of peak FORCE inside
%     the operating range - the defect of the previous linear model),
%   * cornering stiffness rises with load and saturates (pKy2),
%   * camber thrust with an optimum lean (about -3 deg),
%   * combined slip reduces lateral force under drive/brake,
%   * odd symmetry, finite everywhere.
% WHAT IT IS NOT: fitted data for this team's tyre. Real Hoosier / FSAE TTC
% data is NDA-protected and cannot be reproduced here; when the team has
% it, tires/fitTireModel.m fits this same parameter set to it.
%
% Units: forces N, loads N, slip angle deg (input), slip ratio [-], camber
% deg (SAE: negative = top of tyre inboard), radius m.
% Validity envelope (tireValidity.m clamps + warns outside it):
%   Fz 150..2500 N, |alpha| <= 15 deg, |kappa| <= 0.30, camber -6..+3 deg.
tp = struct();
tp.model = 'mf52';
tp.name  = 'Representative FSAE slick (MF 5.2-style, NOT team data)';
tp.Fz0 = 1000;      % N, nominal load
tp.R0  = 0.2286;    % m, unloaded radius (matches car.geometry.wheelRadius_m)
% ---- lateral ----
tp.pCy1 = 1.40;   tp.pDy1 = 1.75;   tp.pDy2 = -0.35;  tp.pDy3 = 18.0;   % camber loss (rad^-2): optimum lean ~3 deg
tp.pEy1 = -1.50;  tp.pEy2 = -0.30;                    % curvature: peak slip angle ~7-8 deg at Fz0
tp.pKy1 = 33.0;   tp.pKy2 = 2.20;   tp.pKy3 = 0.10;   % cornering stiffness ~25 kN/rad (440 N/deg) at Fz0, saturating
tp.pHy1 = 0;      tp.pHy2 = 0;      tp.pHy3 = -0.05;   % small ply-steer/camber shift
tp.pVy1 = 0;      tp.pVy2 = 0;      tp.pVy3 = -3.30;  tp.pVy4 = 0.60;   % camber thrust (rad^-1): ~+5 % peak Fy at -3 deg
% ---- longitudinal ----
tp.pCx1 = 1.60;   tp.pDx1 = 1.85;   tp.pDx2 = -0.30;
tp.pEx1 = -0.50;  tp.pEx2 = 0;      tp.pEx3 = 0;
tp.pKx1 = 25.0;   tp.pKx2 = -1.0;   tp.pKx3 = 0.20;
tp.pHx1 = 0;      tp.pVx1 = 0;
% ---- combined slip (cosine weighting) ----
tp.rBx1 = 12.0;   tp.rBx2 = 10.0;   tp.rCx1 = 1.0;
tp.rBy1 = 8.0;    tp.rBy2 = 6.0;    tp.rCy1 = 1.0;
% ---- aligning moment (pneumatic trail, simplified MF form) ----
tp.qDz1 = 0.10;   tp.qDz2 = -0.02;  tp.qBz1 = 8.0;   tp.qCz1 = 1.2;   % trail t = qDz*R0*(Fz/Fz0)*cos(qCz*atan(qBz*alpha))
% ---- relaxation lengths (transient model) ----
tp.sigma_y0 = 0.30;   % m (constant; the transient model uses it as is)
tp.sigma_x0 = 0.15;   % m
% ---- friction ellipse exponent kept for the QSS combined-limit fallback ----
tp.ellipse_exp = 2;
% ---- validity envelope ----
tp.valid = struct('Fz', [150 2500], 'alpha_deg', 15, 'kappa', 0.30, 'camber_deg', [-6 6]);   % camber envelope symmetric: it is applied to the ISO inclination, which flips sign between the two sides
% ---- kept for callers that read the old linear-model fields (derived) ----
tp.muy0 = tp.pDy1;  tp.mux0 = tp.pDx1;
end
