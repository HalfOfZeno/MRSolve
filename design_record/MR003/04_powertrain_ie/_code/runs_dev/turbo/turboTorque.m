function [T, d] = turboTorque(rpm, ep, tp)
%TURBOTORQUE Restricted, turbocharged torque curve [N*m] for the turbo study (19 Nov 2026, shadow: runs/_dev/turbo).
% Same engine equations as engine_torque_restricted (mode 3): indicated torque from the delivered air (ISFC / AFR),
% minus engine_friction_torque, minus pumping. Differences for FS 2027 CV 1.7.1 turbo order (restrictor -> compressor ->
% throttle -> charge cooler -> engine):
%   - the restrictor feeds the COMPRESSOR INLET (p1 below ambient); choked ceiling unchanged
%   - manifold density = (p_man / p0) * (T0 / T_man); T_man from compressor efficiency and charge-cooler effectiveness
%   - boost available = turbine power >= compressor power with the wastegate closed (turbine as a nozzle that chokes at
%     the catalogue corrected flow); above the target the wastegate opens and p3 follows the power balance
%   - pumping = ((p3 - p4) - (p_man - p0)) * Vd / (4 pi)
% tp: pManCap_Pa, torqueCap_Nm, etaC, etaTM, epsIC, dpIC_Pa, T3_K, p4_Pa, pulse, indEff, turbFlow_kgps, flowFrac
g = 1.4; R = 287; ge = 1.33; cpa = 1005; cpe = ge * R / (ge - 1);
p0 = ep.ambient_P0_Pa; T0 = ep.ambient_T0_K; A = pi / 4 * (ep.restrictor_d_mm / 1000)^2; Vd = ep.displacement_cc * 1e-6;
choke = (2 / (g + 1))^((g + 1) / (2 * (g - 1))); prc = (2 / (g + 1))^(g / (g - 1));
chokeE = (2 / (ge + 1))^((ge + 1) / (2 * (ge - 1))); prcE = (2 / (ge + 1))^(ge / (ge - 1));
mCh = ep.restrictor_Cd * A * p0 * sqrt(g / (R * T0)) * choke; mCap = tp.pulse * mCh * tp.flowFrac;
Tun = cbr600rr_torque_unrestricted(rpm, ep); Tf = engine_friction_torque(rpm, ep); w = rpm * 2 * pi / 60;
kAir = ep.isfc_kg_per_kWh / 3600 * ep.afr; d0 = ep.beta .* (Tun + Tf) .* w / 1000 .* kAir;
% restrictor: compressor-inlet pressure for a given flow (table)
p1g = linspace(0.30 * p0, 0.99999 * p0, 4000); pt = p0 - (p0 - p1g) / (1 - ep.eta_rec); pr = max(pt / p0, 1e-6);
sup = ep.restrictor_Cd * A * p0 / sqrt(R * T0) * sqrt(max(2 * g / (g - 1) * (pr.^(2 / g) - pr.^((g + 1) / g)), 0)); sup(pr <= prc) = mCh;
sup = tp.pulse * sup; [su, iu] = unique(sup, 'stable'); P1 = @(m) interp1(su, p1g(iu), min(max(m, min(su)), max(su)), 'linear');
% turbine: nozzle that chokes at the catalogue corrected flow (reference 288.15 K, 101325 Pa)
At = tp.turbFlow_kgps / (101325 / sqrt(R * 288.15) * sqrt(ge) * chokeE);
psi = @(q) (q <= prcE) .* (sqrt(ge) * chokeE) + (q > prcE) .* sqrt(max(2 * ge / (ge - 1) * (q.^(2 / ge) - q.^((ge + 1) / ge)), 0));
mT = @(p3) At .* p3 ./ sqrt(R * tp.T3_K) .* psi(tp.p4_Pa ./ p3);              % turbine flow at inlet pressure p3
wT = @(p3) cpe * tp.T3_K * tp.etaTM .* (1 - (tp.p4_Pa ./ p3).^((ge - 1) / ge));  % specific work
p3g = linspace(tp.p4_Pa * 1.0001, 6e5, 6000); mTg = mT(p3g);
n = numel(rpm); T = zeros(size(rpm)); f = {'pMan', 'm', 'PRc', 'p1', 'Tman', 'p3', 'wgOpen', 'corrFlow_lbmin', 'TNA', 'limit'};
for k = 1:numel(f), d.(f{k}) = zeros(size(rpm)); end
pm = (0.60 * p0 : 500 : tp.pManCap_Pa)';
for i = 1:n
    best = []; 
    for j = 1:numel(pm)
        m = d0(i) * pm(j) / p0; PRc = 1; Tm = T0; p1 = p0;
        for it = 1:40
            p1 = P1(m); PRc = max((pm(j) + tp.dpIC_Pa) / p1, 1);
            T2 = T0 * (1 + (PRc^((g - 1) / g) - 1) / tp.etaC); Tm = T2 - tp.epsIC * (T2 - T0);
            mn = d0(i) * (pm(j) / p0) * (T0 / Tm); if abs(mn - m) < 1e-7, m = mn; break, end
            m = 0.5 * m + 0.5 * mn;
        end
        if m > mCap, lim = 2; break, end
        Wc = m * cpa * T0 * (PRc^((g - 1) / g) - 1) / tp.etaC; me = m * (1 + 1 / ep.afr);
        p3c = interp1(mTg, p3g, min(me, max(mTg)), 'linear');                 % wastegate closed: all the exhaust through the turbine
        if me >= max(mTg), p3c = p3g(end); end
        Wt = me * wT(p3c);
        if Wt + 1e-9 < Wc, lim = 1; break, end                                 % not enough turbine power: boost threshold
        if Wc <= 0, p3 = p3g(1); wg = 1;                                        % no boost asked: wastegate open, turbine idles
        else
            q = mT(p3g) .* wT(p3g) - Wc; kq = find(q >= 0, 1); p3 = min(p3g(max(kq, 1)), p3c); wg = p3 < p3c - 50;
        end
        Tq = tp.indEff * (m / kAir) * 1000 / w(i) - Tf(i) - ((p3 - tp.p4_Pa) - (pm(j) - p0)) * Vd / (4 * pi);
        if Tq > tp.torqueCap_Nm, lim = 3; break, end
        best = struct('T', Tq, 'pMan', pm(j), 'm', m, 'PRc', PRc, 'p1', p1, 'Tman', Tm, 'p3', p3, 'wg', wg); lim = 4;
    end
    if isempty(best), T(i) = 0; continue, end
    T(i) = max(best.T, 0); d.pMan(i) = best.pMan; d.m(i) = best.m; d.PRc(i) = best.PRc; d.p1(i) = best.p1; d.Tman(i) = best.Tman;
    d.p3(i) = best.p3; d.wgOpen(i) = best.wg; d.limit(i) = lim;
    d.corrFlow_lbmin(i) = best.m * 132.277 * sqrt((T0 * 1.8) / 545) / ((best.p1 / 6894.76) / 13.95);   % Garrett: W sqrt(T1 / 545 R) / (P1 / 13.95 psia)
end
d.TNA = engine_torque_restricted(rpm, ep); d.mChoked = mCh; d.mCap = mCap; d.d0 = d0; d.At_m2 = At;
% limit: 1 = boost threshold (turbine power), 2 = restrictor flow, 3 = torque cap, 4 = manifold-pressure cap
end
