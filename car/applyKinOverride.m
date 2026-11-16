function d = applyKinOverride(d, ko, car)
%APPLYKINOVERRIDE Set chosen corner-geometry quantities on car.derived to TARGET values, without touching the linkage
% (16 Nov 2026). carDerive applies it after the kinematics cache whenever car.kinOverride is present, so the cache never
% holds an override and every consumer (carVehicleParams -> build_ggv, transientBuildModel -> the MMM / QSS) sees the
% same numbers. Purpose: PRICE one quantity at a time on the scorer (opt/rankingStudyV2.m, user 16 Nov 2026: "Re-price").
%
%   d = applyKinOverride(d, ko, car)
%   ko.rollCamberCoeff [F R]  camber to ground per degree of body roll at ride, OUTER wheel (1 = rigid with the body,
%                             0 = fully compensated: kinematics/core/runRollSweep's definition). Set by adding a uniform
%                             camber gain dg (deg per mm of wheel travel, SAE per-wheel sign) to the chassis camber
%                             curves. In roll phi the outer wheel rises z = (t/2) tan(phi), so
%                                 k = k0 + dg (t/2) pi/180   ->   dg = (k* - k0) / ((t/2) pi/180)
%                             (Milliken RCVD ch. 17: camber change in roll = body roll + camber gain x wheel travel).
%                             Applied to d.travelCurves (transient model camber table), d.rollCurves (outer +dg z,
%                             inner -dg z) and the scalars (carVehicleParams roll_camber_coeff_*).
%   ko.rcHeight_m      [F R]  static roll-centre height (m); the migration with roll keeps its shape (curve shifted)
%   ko.antiDive, ko.antiSquat fractions (0.30 = 30 %), replace the anti-geometry at ride
% NaN (or a missing field) keeps the car's own value. TARGET-based, so applying it twice gives the same d (idempotent):
% the second pass finds k0 = k*, h0 = h* and adds nothing. d.kinOverride records what was applied.
if nargin < 3, error('applyKinOverride:args', 'applyKinOverride(d, ko, car)'); end
[hpF, hpR] = carHardpoints(car);
tr = 2 * abs([hpF.wheel.center0(2), hpR.wheel.center0(2)]);      % track, mm (runRollSweep's 2 |y_wc|)
Ax = {'Front', 'Rear'}; ax = {'front', 'rear'}; ab = {'F', 'R'};
kT = pick(ko, 'rollCamberCoeff');
for a = 1:2
    if ~isfinite(kT(a)), continue, end
    k0 = d.(['rollCamberCoeff' Ax{a}]);
    dg = (kT(a) - k0) / (tr(a) / 2 * pi / 180);
    if dg ~= 0
        tc = d.travelCurves.(ax{a}); tc.camber_deg = tc.camber_deg + dg * tc.travel_mm; d.travelCurves.(ax{a}) = tc;
        rc = d.rollCurves; z = tr(a) / 2 * tand(rc.(['roll' ab{a}]));
        rc.(['camberOuter' ab{a}]) = rc.(['camberOuter' ab{a}]) + dg * z;
        rc.(['camberInner' ab{a}]) = rc.(['camberInner' ab{a}]) - dg * z;
        d.rollCurves = rc;
    end
    d.(['rollCamberCoeff' Ax{a}]) = kT(a);
    if isfield(d, 'handoff'), d.handoff.(['roll_camber_coeff_' ax{a}]) = kT(a); end
end
hT = pick(ko, 'rcHeight_m');
for a = 1:2
    if ~isfinite(hT(a)), continue, end
    rc = d.rollCurves; f = ['rcHeight' ab{a} '_mm'];
    h0 = interp1(rc.(['roll' ab{a}]), rc.(f), 0, 'linear', 'extrap');
    rc.(f) = rc.(f) + (1000 * hT(a) - h0); d.rollCurves = rc;
    d.(['rcHeight' Ax{a} '_m']) = hT(a);
    if isfield(d, 'handoff'), d.handoff.(['roll_center_height_' ax{a} '_m']) = hT(a); end
end
ad = pick(ko, 'antiDive'); as = pick(ko, 'antiSquat');
if isfinite(ad(1)), d.antiDiveFront_pct = 100 * ad(1); end
if isfinite(as(1)), d.antiSquatRear_pct = 100 * as(1); end
d.kinOverride = ko;
end

function v = pick(ko, f)
v = [NaN NaN];
if isfield(ko, f) && ~isempty(ko.(f)), x = double(ko.(f)(:)'); v(1:min(2, numel(x))) = x(1:min(2, numel(x))); end
end
