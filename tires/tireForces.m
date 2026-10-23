function [Fx, Fy, Mz, d] = tireForces(alpha_deg, kappa, Fz, gamma_deg, tp, checkValidity)
%TIREFORCES Magic-Formula (MF 5.2-style) tyre forces with combined slip,
% camber and aligning moment. Vectorised over any common size.
%
%   [Fx, Fy, Mz, d] = tireForces(alpha_deg, kappa, Fz, gamma_deg, tp)
%   alpha_deg : slip angle [deg], positive = tyre heading left of its velocity
%               (produces POSITIVE Fy, i.e. the standard "Fy = C*alpha" sign)
%   kappa     : longitudinal slip ratio [-], positive = driving
%   Fz        : vertical load [N]
%   gamma_deg : inclination angle [deg] in the MF / ISO sense: positive =
%               the top of the tyre leans to the RIGHT of its heading (the
%               +Fy side is the left). Camber thrust is generated TOWARD
%               the side the top leans to, so gamma < 0 (leaning left)
%               ADDS Fy. For a RIGHT-side wheel this equals the SAE
%               per-wheel camber (negative = top inboard); for a LEFT-side
%               wheel it is MINUS the SAE camber (transientDerivs.m does
%               that conversion). The QSS passes minus its "camber toward
%               the turn" (see tire_peak_forces.m). The validity envelope
%               is symmetric for that reason.
%   tp        : tire_params_mf52() struct (tp.model = 'mf52')
%   checkValidity : optional, default true - clamp inputs to tp.valid and warn;
%               pass false when the caller has already clamped them (fast path)
%   d         : diagnostics: mux, muy (peak friction), Cy (cornering
%               stiffness N/rad), Cx (slip stiffness N), Gxa, Gyk (combined-
%               slip weights), t (pneumatic trail m), clamped flags
%
% Equations follow Pacejka, "Tire and Vehicle Dynamics", MF 5.2 (pure slip
% Fy0/Fx0 with dfz load scaling, cosine-weighting for combined slip, camber
% through pDy3/pHy3/pVy3-4/pKy3), all scaling factors lambda = 1. The
% relaxation lengths tp.sigma_y0 / sigma_x0 are constants (not load-scaled).
flags = false;
if coder.target('MATLAB') && (nargin < 6 || checkValidity)
    [Fz, alpha_deg, kappa, gamma_deg, flags] = tireValidity(Fz, alpha_deg, kappa, gamma_deg, tp);
end   % (the transient solver's MEX build clamps the inputs itself - fast path)
a = deg2rad(alpha_deg); g = deg2rad(gamma_deg);
dfz = (Fz - tp.Fz0) ./ tp.Fz0;
% ---- pure lateral ----
Cy  = tp.pCy1;
muy = (tp.pDy1 + tp.pDy2 .* dfz) .* (1 - tp.pDy3 .* g.^2);
muy = max(muy, 0.05);
Dy  = muy .* Fz;
Ey  = (tp.pEy1 + tp.pEy2 .* dfz);  Ey = min(Ey, 1);
Kya = tp.pKy1 .* tp.Fz0 .* sin(2 .* atan(Fz ./ (tp.pKy2 .* tp.Fz0))) .* (1 - tp.pKy3 .* abs(g));
By  = Kya ./ max(Cy .* Dy, 1e-6);
SHy = (tp.pHy1 + tp.pHy2 .* dfz) + tp.pHy3 .* g;
SVy = Fz .* ((tp.pVy1 + tp.pVy2 .* dfz) + (tp.pVy3 + tp.pVy4 .* dfz) .* g);
ay  = a + SHy;
Fy0 = Dy .* sin(Cy .* atan(By .* ay - Ey .* (By .* ay - atan(By .* ay)))) + SVy;
% ---- pure longitudinal ----
Cx  = tp.pCx1;
mux = max(tp.pDx1 + tp.pDx2 .* dfz, 0.05);
Dx  = mux .* Fz;
Ex  = min(tp.pEx1 + tp.pEx2 .* dfz + tp.pEx3 .* dfz.^2, 1);
Kxk = Fz .* (tp.pKx1 + tp.pKx2 .* dfz) .* exp(tp.pKx3 .* dfz);
Bx  = Kxk ./ max(Cx .* Dx, 1e-6);
kx  = kappa + tp.pHx1;
Fx0 = Dx .* sin(Cx .* atan(Bx .* kx - Ex .* (Bx .* kx - atan(Bx .* kx)))) + tp.pVx1 .* Fz;
% ---- combined slip (cosine weighting) ----
Bxa = tp.rBx1 .* cos(atan(tp.rBx2 .* kappa));
Gxa = cos(tp.rCx1 .* atan(Bxa .* a));                  % reduction of Fx by slip angle
Byk = tp.rBy1 .* cos(atan(tp.rBy2 .* a));
Gyk = cos(tp.rCy1 .* atan(Byk .* kappa));              % reduction of Fy by slip ratio
Fx = Fx0 .* Gxa;
Fy = Fy0 .* Gyk;
% ---- aligning moment: pneumatic trail times lateral force ----
Dt = (tp.qDz1 + tp.qDz2 .* dfz) .* tp.R0 .* (Fz ./ tp.Fz0);
t  = Dt .* cos(tp.qCz1 .* atan(tp.qBz1 .* a));
Mz = -t .* Fy;
if nargout > 3
    d = struct('mux', mux, 'muy', muy, 'Cy', Kya, 'Cx', Kxk, 'Gxa', Gxa, 'Gyk', Gyk, 't', t, ...
        'Fy0', Fy0, 'Fx0', Fx0, 'SVy', SVy, 'SHy', SHy, 'flags', flags);
end
end
