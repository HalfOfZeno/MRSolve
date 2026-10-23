function tp = tire_params_prior()
%TIRE_PARAMS_PRIOR Engineering PRIOR for the team's slick when no TTC data exist
% (24 Oct 2026). Replaces the optimistic tire_params_mf52 defaults as car.tires.
%
% WHY A PRIOR, NOT A GUESS. Without TTC the absolute grip is unknown, so this
% set is built the way a design engineer bounds an unknown: (1) anchor the
% nominal on what an 18.0x7.5-10 / 6-7 in rim Hoosier-class slick delivers ON
% ASPHALT (not on the lab belt - TTC peaks run ~35-40 % higher than any course
% because of the road-surface factor, Pacejka lambda_mu ~0.6-0.7), (2) attach
% an explicit uncertainty BOX to every coefficient that matters, (3) let
% sweep/tyreRobustness.m push every design through that box, so a result is
% only trusted if it holds across the whole box.
%
% NOMINAL ANCHORS (at Fz0 = 1000 N, zero camber, asphalt, ~12 psi, warm):
%   peak lateral  mu_y = 1.50   (pDy1; was 1.75 in the old default - that gave a
%                                4.35 s skidpad, ~1.95 g, a world-class number)
%   peak longit.  mu_x = 1.62   (pDx1; driving slightly above lateral on slicks)
%   load sensitivity  dmu_y/d(Fz/Fz0) = -0.35 (pDy2), dmu_x = -0.30 (pDx2):
%       mu falls ~0.35 per extra Fz0 of load - the reason load transfer costs grip
%   cornering stiffness ~ 434 N/deg at Fz0 (pKy1 = 33): ~0.43 N/N/deg, slick class
%   camber: optimum lean ~3 deg, loss quadratic (pDy3 = 18 rad^-2)
% UNCERTAINTY BOX (tp.unc) - the ensemble in tireEnsemble.m spans these:
%   lambdaMu   [0.85 1.08] x on the whole mu(Fz) curve: pDy1, pDy2, pDx1, pDx2
%              (surface, temperature, pressure, batch - Pacejka's lambda_mu)
%   loadSens   [-0.24 -0.15] = pDy2 / pDy1 (how hard load transfer bites, as a
%              share of the grip so the peak force keeps rising to 2500 N:
%              mu*Fz saturates at Fz0 (pDy1 - pDy2) / (-2 pDy2), >= 2.5 Fz0
%              needs pDy2 >= -pDy1 / 4)
%   pKy1scale  [0.75 1.25]                 (stiffness: transient/balance, not QSS limit)
%   pDy3       [12 24]                     (camber sensitivity -> static camber choice)
%   pKx1scale  [0.75 1.25]                 (traction/braking slip stiffness)
%   sigmaScale [0.70 1.40]                 (relaxation length -> transient response)
tp = tire_params_mf52();
tp.name  = 'Hoosier-class 18x7.5-10 slick PRIOR on asphalt (NOT team TTC data)';
tp.pDy1  = 1.50;  tp.pDy2 = -0.35;
tp.pDx1  = 1.62;  tp.pDx2 = -0.30;
tp.muy0  = tp.pDy1;  tp.mux0 = tp.pDx1;
tp.unc = struct( ...
    'lambdaMu',   [0.85 1.08], ...
    'loadSens',   [-0.24 -0.15], ...
    'pKy1scale',  [0.75 1.25], ...
    'pDy3',       [12 24], ...
    'pKx1scale',  [0.75 1.25], ...
    'sigmaScale', [0.70 1.40]);
tp.unc.note = ['Bounds are engineering judgement for an un-tested Hoosier-class slick on asphalt; ' ...
    'replace by fitTireModel on TTC data and delete tp.unc when real data exist.'];
tp.prior = struct('muY_at_Fz0', 1.50, 'muX_at_Fz0', 1.62, 'basis', 'asphalt, 12 psi, warm, 18.0x7.5-10 on 7 in rim');
end
