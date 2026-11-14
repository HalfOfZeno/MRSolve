function [tp, ok, info] = tireFromPhysical(tp0, ph)
%TIREFROMPHYSICAL Refit the MF 5.2 coefficients so the tyre has the given
% PHYSICAL properties at Fz0 (8 Nov 2026) - the inverse of tirePhysicalParams.m.
%
% CONTRACT
%   [tp, ok, info] = tireFromPhysical(tp0, ph)
%   tp0 : base MF 5.2 set (every coefficient not listed below is kept: load trends pEy2, pKy3, pHy3, pVy4, combined
%         slip, aligning moment, pressure terms)
%   ph  : struct with any of the tirePhysicalParams.m fields; missing ones keep tp0's value. alphaPeak is taken
%         from ph.aRatio when given (brush-relative), kappaPeak from ph.kRatio likewise; muX keeps tp0's mu_x/mu_y
%         ratio when only muY is given.
%   ok  : true when the refitted curves are admissible MF curves (Guiggiani 2014 sec 2.10): 1 < C < 2, E < 1 (a true
%         maximum) and E > -(1 + C^2/2) (y''(0) < 0: no convex start), lateral AND longitudinal, plus finite values
%   info: E, C (lateral), Ex, Cx, the target alphaPeak / kappaPeak, and a text reason when ~ok
% REFIT (Guiggiani 2014 eq 2.82-2.87, closed form at Fz0, gamma = 0):
%   D = mu Fz0 -> pDy1 = muY, pDy2 = loadSensY muY
%   Kya(Fz) = pKy1 Fz0 sin(2 atan(Fz / (pKy2 Fz0)))  ->  pKy2 = FzSat / Fz0, pKy1 = Calpha / (Fz0 sin(2 atan(1/pKy2)))
%   C = 2 - (2/pi) asin(y_a / D)   (eq 2.83)            -> pCy1
%   B = Calpha / (C D)             (eq 2.84)
%   E = (tan(pi/(2C)) - B x_m) / (atan(B x_m) - B x_m)   (eq 2.85, x_m = alphaPeak in rad)  -> pEy1 (pEy2 kept)
%   camber: dFy/dgamma(0) = Fz0 pVy3 + Kya pHy3 (MF/ISO sign, negative): pVy3, pVy4 and Kya pHy3 scaled by one factor
%   longitudinal likewise: pDx1, pDx2 (tp0's pDx2/pDx1 ratio), pKx1 = CkappaPerFz, pCx1 from slideX, pEx1 from kappaPeak
%   optimum lean g*: pDy3 = |pVy3| / (2 muY g*)  (the QSS peak force mu Fz (1 - pDy3 g^2) + Fz |pVy3| g is maximal at g*)
%   relaxation: sigma_y0 = sigmaY, sigma_x0 scaled by the same factor
if ~(isfield(tp0, 'model') && strcmp(tp0.model, 'mf52')), error('tireFromPhysical:tyre', 'Needs an MF 5.2 base tyre.'); end
p0 = tirePhysicalParams(tp0);
q = p0;
fn = fieldnames(ph);
for k = 1:numel(fn)
    if ~isfield(p0, fn{k}), error('tireFromPhysical:field', 'Unknown physical field "%s".', fn{k}); end
    q.(fn{k}) = ph.(fn{k});
end
if ~isfield(ph, 'muX'), q.muX = q.muY * p0.muX / p0.muY; end
if isfield(ph, 'aRatio') || ~isfield(ph, 'alphaPeak')
    q.alphaPeak = q.aRatio * rad2deg(atan(3 * q.muY * tp0.Fz0 / q.Calpha));
end
if isfield(ph, 'kRatio') || ~isfield(ph, 'kappaPeak')
    q.kappaPeak = q.kRatio * 3 * q.muX / q.CkappaPerFz;
end
pos = [q.muY, q.Calpha, q.FzSat, q.alphaPeak, q.slideY, q.sigmaY, q.muX, q.CkappaPerFz, q.kappaPeak, q.slideX, q.CgammaPerFz, q.camberOptimum_deg];
if any(~isfinite(pos)) || any(pos <= 0) || q.slideY >= 1 || q.slideX >= 1
    error('tireFromPhysical:values', 'Physical parameters must be finite and positive, sliding ratios below 1.');
end
tp = tp0; Fz0 = tp0.Fz0;
% ---- lateral ----
tp.pDy1 = q.muY; tp.pDy2 = q.loadSensY * q.muY;
tp.pKy2 = q.FzSat / Fz0;
tp.pKy1 = q.Calpha / (Fz0 * sin(2 * atan(1 / tp.pKy2)));
C = 2 - 2 / pi * asin(q.slideY); tp.pCy1 = C;
B = q.Calpha / (C * q.muY * Fz0);
E = eFromPeak(B, C, deg2rad(q.alphaPeak));
tp.pEy1 = E;
% camber stiffness: scale the vertical (pVy3, pVy4) and horizontal (pHy3) camber shifts together so their split -
% and with it the sign of the camber thrust at the peak that the QSS uses (tire_peak_forces.m) - is kept
cg0 = -(Fz0 * tp0.pVy3 + p0.Calpha * tp0.pHy3) / Fz0;                 % the base tyre's |dFy/dgamma| / Fz0 (> 0)
sc = q.CgammaPerFz / max(cg0, eps);
tp.pVy3 = tp0.pVy3 * sc; tp.pVy4 = tp0.pVy4 * sc;
tp.pHy3 = tp0.pHy3 * sc * p0.Calpha / q.Calpha;                       % Kya pHy3 keeps its share at the new C_alpha
tp.pDy3 = abs(tp.pVy3) / (2 * q.muY * deg2rad(q.camberOptimum_deg));  % camber loss from the optimum lean
tp.sigma_x0 = tp0.sigma_x0 * q.sigmaY / tp0.sigma_y0; tp.sigma_y0 = q.sigmaY;
% ---- longitudinal ----
tp.pDx1 = q.muX; tp.pDx2 = tp0.pDx2 / tp0.pDx1 * q.muX;
tp.pKx1 = q.CkappaPerFz;
Cx = 2 - 2 / pi * asin(q.slideX); tp.pCx1 = Cx;
Bx = q.CkappaPerFz / (Cx * q.muX);
Ex = eFromPeak(Bx, Cx, q.kappaPeak);
tp.pEx1 = Ex;
tp.muy0 = tp.pDy1; tp.mux0 = tp.pDx1;
if isfield(tp, 'muyAssumed') && isfield(tp0, 'muyAssumed'), tp.muyAssumed = tp0.muyAssumed * q.muY / p0.muY; end
% ---- admissibility (Guiggiani sec 2.10) ----
why = '';
if ~(C > 1 && C < 2), why = 'lateral shape factor C outside (1, 2)'; end
if ~(Cx > 1 && Cx < 2), why = 'longitudinal shape factor outside (1, 2)'; end
if ~(E < 1), why = 'lateral E >= 1: no maximum at the requested peak slip'; end
if ~(Ex < 1), why = 'longitudinal E >= 1'; end
if ~(E > -(1 + C^2 / 2)), why = 'lateral E too negative: convex start (y''''(0) > 0)'; end
if ~(Ex > -(1 + Cx^2 / 2)), why = 'longitudinal E too negative: convex start'; end
if ~all(isfinite([tp.pKy1 tp.pEy1 tp.pEx1 tp.pVy3])), why = 'non-finite coefficient'; end
ok = isempty(why);
info = struct('E', E, 'C', C, 'Ex', Ex, 'Cx', Cx, 'alphaPeak', q.alphaPeak, 'kappaPeak', q.kappaPeak, 'reason', why);
end

function E = eFromPeak(B, C, xm)
% Guiggiani 2014 eq 2.85: the curvature factor that puts the maximum at x_m
E = (tan(pi / (2 * C)) - B * xm) / (atan(B * xm) - B * xm);
end
