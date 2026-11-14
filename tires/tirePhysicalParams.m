function ph = tirePhysicalParams(tp)
%TIREPHYSICALPARAMS The PHYSICAL quantities an MF 5.2 parameter set implies at
% its nominal load Fz0, zero camber, nominal pressure (8 Nov 2026).
% Heissing & Ersoy 2011 sec 2.2.2: Magic-Formula coefficients "are not based on the actual physical properties of the
% tire, but are rather of an abstract nature" - so the uncertainty is sampled in these physical terms and the MF set
% is refitted per sample (tireFromPhysical.m).
%
% CONTRACT
%   ph = tirePhysicalParams(tp)     tp: MF 5.2 struct (tp.model = 'mf52'); errors otherwise
%   ph.muY          peak lateral friction coefficient [-]                     (Guiggiani 2014 eq 2.82, 2.86: D = mu Fz)
%   ph.loadSensY    pDy2 / pDy1: relative fall of mu_y per Fz0 of extra load [-]  (Guiggiani eq 2.86, a1 < 0)
%   ph.Calpha       cornering stiffness at Fz0 [N/rad]                         (Guiggiani eq 2.84 / 2.87: BCD)
%   ph.FzSat        load at which the cornering stiffness peaks = pKy2 Fz0 [N]  (Guiggiani eq 2.87 a4; Genta Fig 2.32)
%   ph.alphaPeak    slip angle of the lateral peak [deg]                        (Guiggiani eq 2.81: x_m)
%   ph.aRatio       alphaPeak / brush full-sliding angle atan(3 mu Fz / C_alpha) [-]  (Guiggiani eq 10.94)
%   ph.slideY       sliding ratio Fy(alpha -> large) / peak = sin(C pi/2) [-]  (Guiggiani eq 2.83: y_a / D)
%   ph.CgammaPerFz  camber stiffness |dFy/dgamma| / Fz0 at alpha = 0 [1/rad]   (Genta 1997 sec 2.6 eq 2.18; Guiggiani eq 10.70)
%   ph.camberOptimum_deg  lean toward the turn that maximises the PEAK lateral force at Fz0 [deg]: the QSS peak
%                   F = mu Fz (1 - pDy3 g^2) + Fz |pVy3| g (tire_peak_forces.m) peaks at g* = |pVy3| / (2 mu pDy3)
%   ph.sigmaY       lateral relaxation length [m] = C_alpha / c_y               (Guiggiani eq 10.116; Heissing eq 2.91)
%   ph.muX, ph.CkappaPerFz [-], ph.kappaPeak [-], ph.kRatio (kappaPeak / (3 mu_x Fz / C_kappa)), ph.slideX [-]
% Peaks: fine grid then a parabolic refinement (|error| < 1e-3 deg / 1e-5 slip).
if ~(isfield(tp, 'model') && strcmp(tp.model, 'mf52')), error('tirePhysicalParams:tyre', 'Needs an MF 5.2 tyre (tp.model = ''mf52'').'); end
Fz0 = tp.Fz0;
tq = tp; if isfield(tq, 'pressure_kPa'), tq = rmfield(tq, 'pressure_kPa'); end   % nominal pressure
al = linspace(0, 25, 2501);
[~, Fy, ~, d] = tireForces(al, zeros(size(al)), Fz0 * ones(size(al)), zeros(size(al)), tq, false);
ph.muY = d.muy(1);
ph.loadSensY = tq.pDy2 / tq.pDy1;
h = 1e-5;
[~, Fp] = tireForces(rad2deg(h), 0, Fz0, 0, tq, false); [~, Fm] = tireForces(-rad2deg(h), 0, Fz0, 0, tq, false);
ph.Calpha = (Fp - Fm) / (2 * h);
ph.FzSat = tq.pKy2 * Fz0;
ph.alphaPeak = peakOf(al, Fy);
ph.aRatio = ph.alphaPeak / rad2deg(atan(3 * ph.muY * Fz0 / ph.Calpha));
ph.slideY = sin(tq.pCy1 * pi / 2);
[~, Fg1] = tireForces(0, 0, Fz0, rad2deg(h), tq, false); [~, Fg0] = tireForces(0, 0, Fz0, -rad2deg(h), tq, false);
ph.CgammaPerFz = abs(Fg1 - Fg0) / (2 * h) / Fz0;
ph.camberOptimum_deg = rad2deg(abs(tq.pVy3) / (2 * ph.muY * tq.pDy3));
ph.sigmaY = tq.sigma_y0;
kk = linspace(0, 0.6, 3001);
[Fx, ~, ~, dx] = tireForces(zeros(size(kk)), kk, Fz0 * ones(size(kk)), zeros(size(kk)), tq, false);
ph.muX = dx.mux(1);
Fxp = tireForces(0, 1e-6, Fz0, 0, tq, false); Fxm = tireForces(0, -1e-6, Fz0, 0, tq, false);
ph.CkappaPerFz = (Fxp - Fxm) / 2e-6 / Fz0;
ph.kappaPeak = peakOf(kk, Fx);
ph.kRatio = ph.kappaPeak / (3 * ph.muX / ph.CkappaPerFz);
ph.slideX = sin(tq.pCx1 * pi / 2);
end

function xp = peakOf(x, y)
[~, i] = max(y);
if i == 1 || i == numel(x), error('tirePhysicalParams:noPeak', 'No interior force peak on the evaluation grid.'); end
y1 = y(i-1); y2 = y(i); y3 = y(i+1); hx = x(i+1) - x(i);
den = y1 - 2 * y2 + y3;
if den < 0, xp = x(i) + 0.5 * hx * (y1 - y3) / den; else, xp = x(i); end
end
