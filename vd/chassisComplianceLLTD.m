function [LLTD_front_eff, info] = chassisComplianceLLTD(Kf, Kr, Kc, a_f)
%CHASSISCOMPLIANCELLTD Elastic lateral-load-transfer distribution with a
% torsionally compliant chassis in series with the two axle roll
% stiffnesses (24 Oct 2026).
%
%   [LLTD_front_eff, info] = chassisComplianceLLTD(Kf, Kr, Kc, a_f)
%     Kf, Kr : front / rear axle roll stiffness (springs + bar), N m/deg
%     Kc     : chassis torsional stiffness, N m/deg (inf = rigid, 0 = none);
%              scalar or a vector (one result per element)
%     a_f    : the front share of the SPRUNG-mass roll moment (the sprung
%              CG's front weight fraction)
%   LLTD_front_eff : front share of the ELASTIC lateral load transfer
%   info.phi_f, info.phi_r  roll of the front / rear end per unit roll
%                           moment (deg per N m)
%   info.twist              chassis twist phi_f - phi_r per unit moment
%   info.LLTD_rigid         Kf / (Kf + Kr), today's value
%   info.Kc_over_Ktotal     Kc / (Kf + Kr) - above ~3-5 the balance stops moving
%
% Three-spring model (Milliken & Milliken, RCVD ch. 18; Deakin, Crolla,
% Ramirez, Hanley, SAE 2000-01-3554): the front end rolls phi_f against
% Kf, the rear end phi_r against Kr and the chassis twists (phi_f - phi_r)
% against Kc. The sprung-mass roll moment M is applied a_f at the front
% and (1 - a_f) at the rear:
%     Kf*phi_f + Kc*(phi_f - phi_r) = a_f*M
%     Kr*phi_r - Kc*(phi_f - phi_r) = (1 - a_f)*M
% Solving the 2x2 system per unit M (det = Kf*Kr + Kc*(Kf + Kr)):
%     phi_f = (Kr*a_f + Kc) / det,   phi_r = (Kf*(1 - a_f) + Kc) / det
% and the elastic front share is Kf*phi_f / (Kf*phi_f + Kr*phi_r), which
% closes to
%     LLTD = Kf*(Kr*a_f + Kc) / (Kf*Kr + Kc*(Kf + Kr)).
% Limits: Kc -> inf gives Kf/(Kf+Kr) (a rigid frame transmits the whole
% split set by the springs and bars); Kc -> 0 gives a_f (with no frame
% each end can only react the moment applied to it, so the bars cannot move
% the balance at all). In between the function is monotone in Kc, so a
% soft frame always pulls the balance from the stiffness split toward the
% mass split - the reason a stiff frame is needed for bars to tune balance.
Kc = double(Kc);
Kf = double(Kf); Kr = double(Kr); a_f = double(a_f);
Kt = Kf + Kr;
if Kt <= 0
    LLTD_rigid = NaN;
else
    LLTD_rigid = Kf / Kt;
end
LLTD_front_eff = nan(size(Kc));
phi_f = nan(size(Kc)); phi_r = nan(size(Kc));
for i = 1:numel(Kc)
    kc = Kc(i);
    if isinf(kc)                                 % rigid frame: both ends roll together
        LLTD_front_eff(i) = LLTD_rigid;
        if Kt > 0, phi_f(i) = 1 / Kt; phi_r(i) = 1 / Kt; end
    elseif kc <= 0                               % no frame: each end reacts its own share
        LLTD_front_eff(i) = a_f;
        if Kf > 0, phi_f(i) = a_f / Kf; end
        if Kr > 0, phi_r(i) = (1 - a_f) / Kr; end
    else
        det = Kf * Kr + kc * Kt;
        if det <= 0, continue, end
        phi_f(i) = (Kr * a_f + kc) / det;
        phi_r(i) = (Kf * (1 - a_f) + kc) / det;
        LLTD_front_eff(i) = Kf * (Kr * a_f + kc) / det;
    end
end
info = struct();
info.phi_f = phi_f;
info.phi_r = phi_r;
info.twist = phi_f - phi_r;
info.LLTD_rigid = LLTD_rigid;
info.Kc_NmPerDeg = Kc;
if Kt > 0, info.Kc_over_Ktotal = Kc / Kt; else, info.Kc_over_Ktotal = nan(size(Kc)); end
info.a_f = a_f;
end
