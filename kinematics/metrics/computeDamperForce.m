function F = computeDamperForce(vDamperMmPerS, vp)
%COMPUTEDAMPERFORCE Estimated damper force (N) at a given damper-ROD
%   velocity (mm/s, signed: positive = compression/bump, negative =
%   rebound/droop), for this project's actual specified damper - an Ohlins
%   TTX25 MkII (2015), C12/R12 valve spec (confirmed 2026-09-22, see
%   config/vehicleParams.m's damper block and ASSUMPTIONS.md for the
%   source datasheets).
%
%   THIS IS A SIMPLIFIED BILINEAR APPROXIMATION, NOT THE REAL VALVE MODEL.
%   The TTX25 MkII is a genuinely 4-way independently adjustable twin-tube
%   damper - separate low-speed and high-speed poppet/needle valves for
%   BOTH compression and rebound (confirmed by the Cane Creek TTX-25
%   architecture cutaway in the project's FSAE_Schematic_2014.pdf: LSC,
%   HSC, LSR, HSR are four distinct adjusters, plus a remote gas reservoir
%   isolated by a dividing piston). Its real force-velocity curve is a
%   smooth, continuously-varying nonlinear function of all four adjuster
%   positions (see _TTX25_MkII_Dyno_N_vs_mmps.pdf, the actual Ohlins dyno
%   sheet). That PDF is a printed chart, not a digitized data file, so
%   this function instead uses the textbook first-pass idealisation of a
%   double-adjustable damper's characteristic - a two-segment curve
%   (low-speed slope up to a knee velocity, then a shallower high-speed
%   slope beyond it) - calibrated as follows, with every assumed number
%   called out explicitly (find these tags in ASSUMPTIONS.md too):
%
%   1) Calibration anchor (REAL, read off the chart): the C12/R12 sheet
%      (the valve spec TTX25 MkII units are actually delivered with for
%      FSAE/QM) shows its STIFFEST recorded setting - LS=0 clicks from
%      closed, HS=4.3 turns from open, i.e. both circuits closed toward
%      their stiffest end - reaching approximately +780N in compression
%      and -684N in rebound at the sweep's top speed (~255mm/s). These are
%      the chart's own auto-scaled axis-extreme labels, not a hand-guessed
%      figure.
%   2) ASSUMED-DAMPER-1: knee velocity = 25mm/s. The LS sweep's own tested
%      click range (0-25 clicks) all sits in this low-velocity region, and
%      the chart visibly rises much more steeply near the origin than it
%      does beyond ~25mm/s - a reasonable, but not chart-measured, place
%      to split the two segments.
%   3) ASSUMED-DAMPER-2: high-speed slope = 25% of the low-speed slope.
%      One equation (the single calibration anchor) cannot solve for two
%      independent slopes; 4:1 is a commonly-cited approximate ratio for
%      this class of racing twin-tube damper.
%   4) ASSUMED-DAMPER-3 and -4: softening the anchor curve for whatever
%      adjuster position is actually configured
%      (vp.damperLSClicksFromClosed, vp.damperHSTurnsFromOpen) is done by
%      a simple LINEAR fraction of each adjuster's own travel range (LS:
%      0=closed/stiffest to 25=open/softest; HS: 4.3=closed/stiffest to
%      0=open/softest - both ranges taken from the dyno sheet's own tested
%      range, not assumed), averaged 50/50 between the two circuits
%      (nothing in the datasheet quantifies their RELATIVE contribution to
%      total force, so equal weighting is the simplest defensible choice),
%      and floored at 35% of the stiffest-setting force even at full soft
%      (a damper is never truly "off").
%
%   Net effect: treat every number this function returns as good to
%   roughly +-30%, not a precise digitization. It is intended for
%   first-pass checks (does a pushrod/bellcrank/mount need to survive
%   roughly this much force?), not for tuning the actual damper. If more
%   accuracy is ever needed, re-derive the anchor points from Ohlins' own
%   raw dyno data file (their dyno software typically exports one
%   alongside the PDF plot) rather than hand-reading the chart further.
%
%   Inputs: vDamperMmPerS (scalar or array, mm/s, + = compression, - =
%   rebound); vp (optional, defaults to vehicleParams()) - uses
%   vp.damperLSClicksFromClosed and vp.damperHSTurnsFromOpen if present.
%
%   REAL-DATA OVERRIDE (added 2026-09-22, see metrics/loadDamperDynoCurve.m):
%   if vp.damperDynoDataPath is set and points to a real digitized dyno
%   CSV, that data is used directly instead of the bilinear approximation
%   below - the approximation exists only because no digitized data
%   existed when this function was first built; it becomes obsolete the
%   moment real data does. Empty/unset (the current default) means nothing
%   changes here - this is a pure opt-in addition, verified not to alter
%   any existing behaviour when vp.damperDynoDataPath is absent or empty.
%
%   Returns F (N, same size as vDamperMmPerS), signed the same way as the
%   input velocity (positive = compression force, negative = rebound
%   force).
if nargin < 2 || isempty(vp)
    vp = vehicleParams();
end

if isfield(vp, 'damperDynoDataPath') && ~isempty(vp.damperDynoDataPath)
    [forceFcn, ok, msg] = loadDamperDynoCurve(vp.damperDynoDataPath);
    if ok
        F = forceFcn(vDamperMmPerS);
        return;
    else
        warning('computeDamperForce:dynoLoadFailed', ...
            'vp.damperDynoDataPath set but could not be used (%s) - falling back to the bilinear approximation.', msg);
    end
end

% ---- Calibration anchor: C12/R12 sheet, stiffest recorded setting -----
vMaxAnchor = 255;               % mm/s, approx top of the dyno sweep
% MR005 spec audit (4 Nov 2026, _TTX25 MkII Dyno N vs mmps.pdf p.2 digitised): 780.6 / 683.8 were the chart's AXIS
% limits; the LS0/HS4.3 curve reads 715 N compression / 614 N rebound at 254.8 mm/s and 374 / 315 N at 25 mm/s (a strongly
% digressive valve: 52 % of the peak by the knee), so the HS / LS slope ratio is ~0.10, not the assumed 0.25. The measured
% curves (kinematics/data/TTX25MkII_C12R12_*.csv) are preferred via damperDynoDataPath.
FCompressionStiffAnchor = 715;  % N, at vMaxAnchor, LS=0 clicks / HS=4.3 turns (digitised)
FReboundStiffAnchor     = 614;  % N (magnitude), at vMaxAnchor, same setting (digitised)

vKnee = 25;            % mm/s - measured LS0/HS4.3: 374 N here
lowHighRatio = 0.10;   % fitted: (715 - 374) / (254.8 - 25) / (374 / 25) = 0.099 (rebound 0.103)

denom = vKnee + lowHighRatio * (vMaxAnchor - vKnee);
kLowCompressionStiff  = FCompressionStiffAnchor / denom;
kHighCompressionStiff = lowHighRatio * kLowCompressionStiff;
kLowReboundStiff       = FReboundStiffAnchor / denom;
kHighReboundStiff      = lowHighRatio * kLowReboundStiff;

% ---- Soften the anchor curve for the currently-configured adjuster
%      position (ASSUMED-DAMPER-3/-4, see header). Both ranges below (LS
%      0-25 clicks, HS 0-4.3 turns) are the dyno sheet's own tested range.
lsClicks = 10; hsTurns = 2;   % fallback defaults if vp lacks the fields
if isfield(vp, 'damperLSClicksFromClosed'), lsClicks = vp.damperLSClicksFromClosed; end
if isfield(vp, 'damperHSTurnsFromOpen'),    hsTurns  = vp.damperHSTurnsFromOpen;    end
lsClicks = min(max(lsClicks, 0), 25);
hsTurns  = min(max(hsTurns, 0), 4.3);

% Warn (non-fatal) if the configured setting isn't one of the TTX25 MkII's
% real physical detents (added 2026-09-27; vp.damperLSClickOptions/
% vp.damperHSTurnOptions, from the same dyno sheet - see
% config/vehicleParams.m). The 0/25 and 0/4.3 endpoints above are real
% regardless, but an in-between value like 12 clicks or 2.5 turns isn't a
% position the physical adjuster can actually be set to.
if isfield(vp, 'damperLSClickOptions') && ~any(abs(vp.damperLSClickOptions - lsClicks) < 1e-9)
    warning('computeDamperForce:notARealLSDetent', ...
        'vp.damperLSClicksFromClosed=%.3g is not one of the TTX25 MkII''s real detents (%s clicks) - check the setting.', ...
        lsClicks, num2str(vp.damperLSClickOptions));
end
if isfield(vp, 'damperHSTurnOptions') && ~any(abs(vp.damperHSTurnOptions - hsTurns) < 1e-9)
    warning('computeDamperForce:notARealHSDetent', ...
        'vp.damperHSTurnsFromOpen=%.3g is not one of the TTX25 MkII''s real detents (%s turns) - check the setting.', ...
        hsTurns, num2str(vp.damperHSTurnOptions));
end

lsFracStiff = 1 - lsClicks/25;     % 1 at fully closed (stiffest), 0 at fully open
hsFracStiff = hsTurns/4.3;         % 1 at fully closed-in (stiffest), 0 at fully open
softFloor = 0.35;                  % ASSUMED-DAMPER-4 (see header)
overallFracStiff = 0.5*lsFracStiff + 0.5*hsFracStiff;   % ASSUMED-DAMPER-3 (see header)
scale = softFloor + (1 - softFloor) * overallFracStiff;

kLowCompression  = kLowCompressionStiff  * scale;
kHighCompression = kHighCompressionStiff * scale;
kLowRebound       = kLowReboundStiff       * scale;
kHighRebound      = kHighReboundStiff      * scale;

% ---- Bilinear force-velocity evaluation, sign-correct. -----------------
F = zeros(size(vDamperMmPerS));
isComp = vDamperMmPerS >= 0;
av = abs(vDamperMmPerS);
lowMask = av <= vKnee;

F(isComp & lowMask)   =  kLowCompression .* av(isComp & lowMask);
F(isComp & ~lowMask)  =  kLowCompression*vKnee + kHighCompression .* (av(isComp & ~lowMask) - vKnee);
F(~isComp & lowMask)  = -kLowRebound .* av(~isComp & lowMask);
F(~isComp & ~lowMask) = -(kLowRebound*vKnee + kHighRebound .* (av(~isComp & ~lowMask) - vKnee));
end
