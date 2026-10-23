function res = computeLoadTransfer(vp, rcHeightFront, rcHeightRear, KphiFront, KphiRear, ayG)
%COMPUTELOADTRANSFER Lateral load transfer at a given lateral acceleration,
%   split into the two textbook terms (Milliken "Race Car Vehicle
%   Dynamics"; this is the standard first-pass hand-calc every FSAE VD sub-
%   team does before ever running a full lap-sim):
%
%   1) GEOMETRIC load transfer - goes straight through the suspension
%      linkage via the roll-centre height, independent of spring/ARB rate.
%      A higher roll centre = more geometric transfer at THAT axle.
%   2) ELASTIC load transfer - goes through the sprung mass rolling about
%      the roll axis and reacting through the springs/ARBs, split between
%      front and rear in proportion to each axle's SHARE of total roll
%      stiffness. This is the term you change by stiffening/softening a
%      spring or swapping an anti-roll bar, WITHOUT touching the geometric
%      term at all - the two are genuinely independent design levers.
%
%   Inputs: vp = vehicleParams(); rcHeightFront/Rear (mm, from a ride-
%   height solve or a roll sweep at zero roll - see main/runDesignAnalysis.m);
%   KphiFront/Rear (N*m/deg, from computeRollStiffness.m); ayG = lateral
%   acceleration in g (dimensionless multiplier, NOT m/s^2 - this cancels
%   the need for g=9.81 anywhere in this function, since every term below
%   is "g's times a weight times a dimensionless ratio").
%
%   3) UNSPRUNG load transfer - the unsprung masses' own lateral inertia
%      acting at their CG height (~ tyre radius), straight into the tyres.
%
%   Roll-axis height at the sprung CG (needed for the elastic term) is
%   interpolated between the front/rear roll-centre heights with the
%   sprung-mass weight distribution.
% FIX (2026-09-24, solver code review finding S12): full Milliken three-
% term split. The GEOMETRIC term now uses the SPRUNG axle weight (it used
% the total axle weight), a separate UNSPRUNG term (unsprung weight x its
% own CG height, ~ tyre radius) is added, and the elastic term uses the
% SPRUNG-mass CG height (derived from the total CG height) instead of the
% combined one. The roll axis height at the CG is interpolated with the
% SPRUNG weight distribution, which makes the moment balance exact:
%   sum over axles of (load transfer * track) = m_total * ay * h_cg.
g = 9.81;
totalWeightN = vp.totalMass * g;
Wf = totalWeightN * vp.frontWeightFraction;
Wr = totalWeightN * (1 - vp.frontWeightFraction);

mU = vp.unsprungMassPerCorner;
if isfield(vp, 'unsprungCgHeightMm') && ~isempty(vp.unsprungCgHeightMm)
    zU = vp.unsprungCgHeightMm;
else
    zU = 0;
end
Wuf = 2 * mU * g;  Wur = 2 * mU * g;          % unsprung weight per axle
Wsf = Wf - Wuf;    Wsr = Wr - Wur;            % sprung weight per axle
sprungMass = vp.totalMass - 4 * mU;
Ws = sprungMass * g;
hS = (vp.totalMass * vp.cgHeight - 4 * mU * zU) / sprungMass;   % sprung-mass CG height, mm

rcAtCG = (rcHeightFront * Wsf + rcHeightRear * Wsr) / Ws;   % roll-axis height under the sprung CG
hPrime = hS - rcAtCG;   % sprung-mass CG height above the roll axis, mm

KphiTotal = KphiFront + KphiRear;

% Single-DOF quasi-static roll gradient (Milliken): the sprung mass's
% overturning moment about the roll axis (Ws * ayG * hPrime, mm -> m) is
% reacted entirely by the combined spring+ARB roll stiffness (one rigid
% chassis, no torsional flex). core/runLateralGSweep.m turns this single
% roll angle into each axle's wheel travel.
rollAngleDeg = (Ws * ayG * hPrime / 1000) / KphiTotal;

geoFront = ayG * Wsf * (rcHeightFront / vp.trackFront);
geoRear  = ayG * Wsr * (rcHeightRear  / vp.trackRear);

elasticFront = ayG * Ws * (hPrime / vp.trackFront) * (KphiFront / KphiTotal);
elasticRear  = ayG * Ws * (hPrime / vp.trackRear)  * (KphiRear  / KphiTotal);

unsprungFront = ayG * Wuf * (zU / vp.trackFront);
unsprungRear  = ayG * Wur * (zU / vp.trackRear);

res = struct();
res.ayG = ayG;
res.hPrime = hPrime;
res.sprungCgHeightMm = hS;
res.rollAngleDeg = rollAngleDeg;
res.rollStiffnessPctFront = 100 * KphiFront / KphiTotal;
res.geoFrontN = geoFront;           res.geoRearN = geoRear;
res.elasticFrontN = elasticFront;   res.elasticRearN = elasticRear;
res.unsprungFrontN = unsprungFront; res.unsprungRearN = unsprungRear;
res.totalFrontN = geoFront + elasticFront + unsprungFront;
res.totalRearN  = geoRear  + elasticRear  + unsprungRear;

% pctLLTFront = front axle's SHARE of total lateral load transfer. Every
% term above is proportional to ayG, so the ratio is computed from the
% per-g coefficients (well defined at ayG = 0 too).
frontCoeff = (Wsf*rcHeightFront + Ws*hPrime*(KphiFront/KphiTotal) + Wuf*zU) / vp.trackFront;
rearCoeff  = (Wsr*rcHeightRear  + Ws*hPrime*(KphiRear /KphiTotal) + Wur*zU) / vp.trackRear;
if (frontCoeff + rearCoeff) ~= 0
    res.pctLLTFront = 100 * frontCoeff / (frontCoeff + rearCoeff);
else
    res.pctLLTFront = NaN; % degenerate: both axles have zero load-transfer coefficient
end

% Per-wheel static + dynamic loads. totalFrontN/totalRearN are PER-WHEEL
% transfers (Milliken's Delta W: the outer wheel gains all of it, the inner
% loses all of it -- that is what makes sum(Delta W * track) = m*ay*h).
% FIX 2026-09-24 (independent review R1-S1): the wheels used to get
% +/- Delta W/2, i.e. only half the roll moment.
% Wheel lift (review R2-S5, same rule as FSAE_LTS tires/four_corner_loads.m):
% an axle cannot transfer more than half its load; once its inner wheel is
% unloaded the excess roll moment passes to the other axle, so the moment
% balance still holds. If both inner wheels are unloaded with moment left
% over, the car is overturning (res.rollover).
tf = vp.trackFront;  tr = vp.trackRear;
dF = res.totalFrontN;  dR = res.totalRearN;
exF = max(dF - Wf/2, 0) * tf;   dF = min(dF, Wf/2);
dR  = dR + exF / tr;
exR = max(dR - Wr/2, 0) * tr;   dR = min(dR, Wr/2);
dF2 = min(dF + exR / tf, Wf/2);
res.rollover = (exR - (dF2 - dF) * tf) > 1e-9 * totalWeightN;
res.innerFrontLifted = dF2 >= Wf/2 - 1e-9 * totalWeightN;
res.innerRearLifted  = dR  >= Wr/2 - 1e-9 * totalWeightN;
res.staticFrontPerWheelN = Wf / 2;
res.staticRearPerWheelN  = Wr / 2;
res.innerFrontWheelN = Wf/2 - dF2;   res.outerFrontWheelN = Wf/2 + dF2;
res.innerRearWheelN  = Wr/2 - dR;    res.outerRearWheelN  = Wr/2 + dR;
res.wheelTransferFrontN = dF2;       % after any wheel-lift redistribution
res.wheelTransferRearN  = dR;
end
