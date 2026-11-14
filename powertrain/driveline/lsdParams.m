function L = lsdParams(lsd, rWheel)
%LSDPARAMS Clutch-pack (Salisbury / ramp) limited-slip differential: defaults,
% validation and the derived locking gains both solvers use (8 Nov 2026).
%
% CONTRACT
%   L = lsdParams()                 the defaults below
%   L = lsdParams(lsd)              fills the missing fields of car.powertrain.driveline.lsd, validates, derives
%   L = lsdParams(lsd, rWheel)      also the wheel-force equivalents (rWheel [m], loaded radius)
%   Errors (loud): unknown field, angle outside (0, 90) deg, negative preload / friction / radii, unknown preloadMode.
%
% INPUT FIELDS (SI; torques are ACROSS THE DIFFERENTIAL, i.e. the difference
% between the two output-shaft torques, and the carrier INPUT torque Tin)
%   rampDrive_deg   ramp angle on power  [deg]; Gadola et al. 2021: 80 = virtually open, 30 = heavy locking
%   rampCoast_deg   ramp angle off power [deg] (same convention)
%   preload_Nm      breakaway locking torque from the preload springs [N m] - MEASURE it (rotate one output with
%                   the other held: designjudges.com "Differential effects" sec 6.4); it is the STATIC value
%   nFaces          friction face pairs per clutch pack [-] (Gadola: 6)
%   muStatic, muDynamic  clutch-pack friction coefficients [-] (Gadola: 0.12 / 0.08, 6-face wet pack)
%   rFrictionOuter_m, rFrictionInner_m, rRamp_m  clutch disc radii and ramp (cross-pin) radius [m]; [] = unknown
%   muRamp          pin / ramp friction [-] (Gadola eq 39), default 0
%   kSecondary      extra locking fraction from bevel-gear / thrust-washer friction [-] (Gadola eq 39: 0.08-0.22), default 0
%   rampGain        lumped n * mu_dynamic * r_eff / r_ramp [-]. Used when the radii are unknown. Default 0.42:
%                   Gadola's reported on-power TB = 2.45 at a 45 deg ramp (TB% = 42 %), i.e. S(45) = 0.42
%                   (cross-checked: their off-power 30 deg gives 0.42 cot 30 = 0.727, TB 6.33 vs 6.34 reported)
%   preloadMode     'additive' (default: the Belleville force ADDS to the ramp thrust on the same pressure rings)
%                   | 'max' (Gadola's description: the ramp only takes over once it exceeds the preload)
%   omStick_radps   7-DOF: relative output-shaft speed below which the static coefficient applies [rad/s], default 1
%   lockHorizon_s   7-DOF: a stuck diff removes any residual speed difference over this time [s], default 0.01
%   qssGrid         QSS (lsdQssAxle): outer-slip grid points of the locked-state search, default 161 (14 Nov 2026).
%                   81 builds the GGV ~1.6x faster with lap times unchanged to 1e-4 s but up to 1.5 % axle-capacity error
%                   (MR002F, 2000 random states) - use it for optimiser inner loops, 161 for scoring.
%                   (>= 5 RK4 steps of 2 ms: |lambda dt| = 0.2, far inside RK4's 2.78 stability limit)
%
% DERIVED (added to L)
%   Sd, Sc    dynamic locking fractions on / off power: dT_max = Tpre + S * |Tin|   [-]
%   SdS, ScS  static (breakaway) fractions                                          [-]
%   Tpre, TpreS  dynamic / static preload locking torque [N m]
%   TBRdrive, TBRcoast  ramp-only torque bias ratios (1 + S) / (1 - S) (Inf once S >= 1: a spool)  [-]
%   Fpre, FpreS  preload as a force difference at the wheels [N] (only with rWheel)
%   preloadMax   1 for preloadMode 'max', else 0 (a double: the transient model is compiled)
%
% THEORY (DESIGN.md sec 1): Gadola et al. 2021 eq 26-28 (axial thrust from the ramp, clutch torque of both packs),
% eq 39 (ramp friction + secondary effects), eq 29-32 (slower / faster shaft torques); Guiggiani 2014 sec 3.11.4
% eq 3.127-3.136 (Willis, torque and power balance, TBR = 1/eta_h); Heissing & Ersoy 2011 sec 3.2.2.2 (locking value,
% the yaw moment of a self-locking diff); Smith, Tune to Win ch 13 pp 149-151 (open on the overrun, locking on power).
%   S(sigma) = rampGain * (cos sigma - muRamp sin sigma) / (sin sigma + muRamp cos sigma) + kSecondary
%   dT_max(Tin) = Tpre + S(sigma_drive) max(Tin, 0) + S(sigma_coast) max(-Tin, 0)       ('additive')
%   static: rampGain and Tpre scale by muStatic / muDynamic; preload_Nm IS the static value.
if nargin < 1 || isempty(lsd), lsd = struct(); end
if nargin < 2, rWheel = []; end
def = struct('rampDrive_deg', 45, 'rampCoast_deg', 60, 'preload_Nm', 35, 'nFaces', 6, ...
    'muStatic', 0.12, 'muDynamic', 0.08, 'rFrictionOuter_m', [], 'rFrictionInner_m', [], 'rRamp_m', [], ...
    'muRamp', 0, 'kSecondary', 0, 'rampGain', 0.42, 'preloadMode', 'additive', 'omStick_radps', 1.0, 'lockHorizon_s', 0.01, 'qssGrid', 161);
derivedNames = {'Sd', 'Sc', 'SdS', 'ScS', 'Tpre', 'TpreS', 'TBRdrive', 'TBRcoast', 'Fpre', 'FpreS', 'preloadMax', 'rEff_m', 'rampGainUsed'};
fn = fieldnames(lsd);
for k = 1:numel(fn)
    if ~isfield(def, fn{k}) && ~any(strcmp(fn{k}, derivedNames))
        error('lsdParams:unknownField', 'Unknown LSD field "%s" (known: %s).', fn{k}, strjoin(fieldnames(def), ', '));
    end
end
L = def;
for k = 1:numel(fn), if isfield(def, fn{k}), L.(fn{k}) = lsd.(fn{k}); end, end
% ---- validation (loud) ----
ang = [L.rampDrive_deg, L.rampCoast_deg];
if any(~isfinite(ang)) || any(ang <= 0) || any(ang >= 90)
    error('lsdParams:angle', 'Ramp angles must lie in (0, 90) deg (got drive %g, coast %g).', L.rampDrive_deg, L.rampCoast_deg);
end
if any(ang < 30 | ang > 80)
    warning('lsdParams:angleRange', 'Ramp angle outside the 30-80 deg range of Gadola et al. 2021 (drive %g, coast %g).', ang(1), ang(2));
end
pos = {'preload_Nm', 'nFaces', 'muStatic', 'muDynamic', 'muRamp', 'kSecondary', 'rampGain', 'omStick_radps', 'lockHorizon_s'};
for k = 1:numel(pos)
    v = L.(pos{k});
    if ~isscalar(v) || ~isfinite(v) || v < 0, error('lsdParams:negative', 'LSD field %s must be a finite scalar >= 0 (got %s).', pos{k}, mat2str(v)); end
end
if L.muDynamic <= 0 || L.muStatic < L.muDynamic
    error('lsdParams:friction', 'Need muStatic >= muDynamic > 0 (got %g / %g).', L.muStatic, L.muDynamic);
end
if L.lockHorizon_s <= 0, error('lsdParams:horizon', 'lockHorizon_s must be > 0.'); end
if ~(isscalar(L.qssGrid) && L.qssGrid == round(L.qssGrid) && L.qssGrid >= 21), error('lsdParams:qssGrid', 'qssGrid must be an integer >= 21 (got %s).', mat2str(L.qssGrid)); end
switch lower(L.preloadMode)
    case 'additive', L.preloadMax = 0;
    case 'max',      L.preloadMax = 1;
    otherwise, error('lsdParams:preloadMode', 'preloadMode must be ''additive'' or ''max'' (got ''%s'').', L.preloadMode);
end
% ---- ramp gain: geometry when the radii are known, else the lumped value ----
geo = ~isempty(L.rFrictionOuter_m) && ~isempty(L.rFrictionInner_m) && ~isempty(L.rRamp_m);
if geo
    Ro = L.rFrictionOuter_m; ri = L.rFrictionInner_m; rr = L.rRamp_m;
    if ~(Ro > ri && ri >= 0 && rr > 0), error('lsdParams:radii', 'Need rFrictionOuter > rFrictionInner >= 0 and rRamp > 0.'); end
    L.rEff_m = 2/3 * (Ro^3 - ri^3) / (Ro^2 - ri^2);              % Gadola eq 27: uniform-pressure friction radius
    L.rampGainUsed = L.nFaces * L.muDynamic * L.rEff_m / rr;
else
    L.rEff_m = NaN;
    L.rampGainUsed = L.rampGain;
end
S = @(sig, gain) gain * (cosd(sig) - L.muRamp * sind(sig)) ./ (sind(sig) + L.muRamp * cosd(sig)) + L.kSecondary;
rs = L.muStatic / L.muDynamic;
L.Sd  = max(S(L.rampDrive_deg, L.rampGainUsed), 0);
L.Sc  = max(S(L.rampCoast_deg, L.rampGainUsed), 0);
L.SdS = max(S(L.rampDrive_deg, L.rampGainUsed * rs), 0);
L.ScS = max(S(L.rampCoast_deg, L.rampGainUsed * rs), 0);
L.TpreS = L.preload_Nm;                     % measured breakaway = static
L.Tpre  = L.preload_Nm / rs;                % slipping
L.TBRdrive = tbr(L.Sd); L.TBRcoast = tbr(L.Sc);
if ~isempty(rWheel)
    if ~(isscalar(rWheel) && rWheel > 0), error('lsdParams:radius', 'rWheel must be a positive scalar [m].'); end
    L.Fpre = L.Tpre / rWheel; L.FpreS = L.TpreS / rWheel;
else
    L.Fpre = NaN; L.FpreS = NaN;
end
end

function t = tbr(S)
if S >= 1, t = Inf; else, t = (1 + S) / (1 - S); end
end
