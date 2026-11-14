function E = ecuParams(ctl)
%ECUPARAMS Traction / launch control of an ignition-cut ECU (MaxxECU-class):
% defaults, validation and sources (8 Nov 2026, DESIGN.md sec 2).
%
% CONTRACT
%   E = ecuParams()        TC and LC OFF (no car.powertrain.control: the suite's old driver-only behaviour)
%   E = ecuParams(ctl)     car.powertrain.control; a given struct turns TC and LC ON unless .tc / .launch say false
%   Errors (loud): unknown field, non-positive time constants, slip target outside (0, 0.5), cutMax outside (0, 1].
%
% FIELDS (SI)
%   tc, launch          logical: closed-loop slip control / launch mode (default true when ctl is given)
%   slipTarget          driven-wheel slip target [-], default 0.10. Source: FS TC studies use ~8 % reference slip
%                       (Biswas & Yadav 2021, via ref/research_aero_novel.md); the team prior tyre peaks at 0.135
%                       (tire_params_prior, Fz0) - a target a little BELOW the peak keeps the tyre on the stable side
%                       of mu(kappa) (Genta 1997 sec 2.5, eq 2.14 and Fig 2.16: past the peak the wheel runs away). Sweep 0.08-0.13.
%   launchSlipTarget    the same during launch (default = slipTarget)
%   slipSignal          'max' (default: the faster driven wheel, so an LSD's inside-wheel spin is caught) | 'mean'
%   vMinRef_mps         slip denominator floor [m/s], default 1.0 (slip = (v_driven - v_ref) / max(v_ref, vMin))
%   ecuPeriod_s         control-loop period [s], default 0.005 - PLACEHOLDER, MaxxECU's TC loop rate is not public
%   ecuDelay_s          sensing + computation delay before a cut request can act [s], default 0.003 - PLACEHOLDER;
%                       the model ADDS one firing interval 30/rpm (4-cylinder 4-stroke: a firing every 180 deg crank)
%   wheelSpeedFilter_s  wheel-speed signal first-order filter [s], default 0.010 - PLACEHOLDER (trigger-wheel tooth
%                       count and averaging window: tau ~ teeth averaged / (teeth per rev x wheel rev/s))
%   cutLevels           cut-pattern resolution [-], default 8 = one pattern over two engine cycles of a 4-cylinder
%                       (8 firing events, steps of 1/8); 0 = continuous. The realised cut is the pattern AVERAGE over
%                       cutLevels firing intervals (first-order lag tau = cutLevels * 30/rpm / 2)
%   cutMax              largest cut fraction [-], default 0.9 - PLACEHOLDER (ECUs limit the cut for engine smoothness)
%   bandwidthFactor     auto gains: crossover wc = bandwidthFactor / tau_total, default 0.5 (integrator + delay plant:
%                       phase margin 90 - 0.5 rad = 61 deg)
%   kp, ki              [] = auto (gain-scheduled from the plant: Kp = wc I_eff V / (R T_wheel), Ki = Kp wc / 4);
%                       numbers = a fixed cut-per-slip-error table gain [1/-] and [1/(- s)]
%   launchCutFloor      cut fraction pre-armed and held while launching (the LC torque limit): a number in [0, cutMax],
%                       or 'auto' (default) = the cut that brings the launch wheel torque down to the driven axle's
%                       peak traction at the launch acceleration (ecuInit.m: tyre model at the squatted rear load) times
%                       launchCalibration - what a team calibrates on the launch map in testing
%   launchCalibration   multiplier on that traction torque for 'auto' [-], default 1.0 (< 1 = a conservative map)
%   launchEnd_mps       end of the launch phase for the QSS / the launch floor [m/s], default 8 (tractionUtil.m)
%   model               QSS treatment of TC: 'physics' (tcQssUtil.m: slip band from the latency) | 'constant'
%                       (the legacy utilisation constants of tractionUtil.m), default 'physics'
%   (utilTC, utilDriver, utilLaunch, utilLaunchDriver: the legacy QSS constants, read by tractionUtil.m)
% RULES (FS Rules 2027 v1.0, searched for traction / launch / slip / torque vectoring / ignition): no rule restricts an
% engine-based traction or launch control on a CV. Related: CV 1.6 (if ETC is used: TPS / APPS plausibility, return
% springs, demonstration at Technical Inspection, CV 1.6.2), T 11.8 (APPS, ETC only), T 6.1.6 (brake-by-wire prohibited
% in manual mode - so brake-based TC is out), T 2.7.4 (no traction agents), CV 4 (the shutdown circuit cuts ignition
% power - TC must cut through the ECU, not the SDC), D 5.2.3 (Acceleration: staged 0.30 m behind the start line).
given = nargin >= 1 && ~isempty(ctl);
if ~given, ctl = struct(); end
def = struct('tc', given, 'launch', given, 'slipTarget', 0.10, 'launchSlipTarget', [], 'slipSignal', 'max', ...
    'vMinRef_mps', 1.0, 'ecuPeriod_s', 0.005, 'ecuDelay_s', 0.003, 'wheelSpeedFilter_s', 0.010, 'cutLevels', 8, ...
    'cutMax', 0.9, 'bandwidthFactor', 0.5, 'kp', [], 'ki', [], 'launchCutFloor', 'auto', 'launchCalibration', 1.0, 'launchEnd_mps', 8, 'model', 'physics', ...
    'utilTC', 0.97, 'utilDriver', 0.90, 'utilLaunch', 0.97, 'utilLaunchDriver', 0.85);
fn = fieldnames(ctl);
for k = 1:numel(fn)
    if ~isfield(def, fn{k}), error('ecuParams:unknownField', 'Unknown car.powertrain.control field "%s" (known: %s).', fn{k}, strjoin(fieldnames(def), ', ')); end
end
E = def;
for k = 1:numel(fn), E.(fn{k}) = ctl.(fn{k}); end
if isempty(E.launchSlipTarget), E.launchSlipTarget = E.slipTarget; end
E.tc = logical(E.tc); E.launch = logical(E.launch);
st = [E.slipTarget, E.launchSlipTarget];
if any(~(st > 0 & st < 0.5)), error('ecuParams:slipTarget', 'Slip targets must lie in (0, 0.5) (got %s).', mat2str(st)); end
pos = {'vMinRef_mps', 'ecuPeriod_s', 'wheelSpeedFilter_s', 'bandwidthFactor', 'launchEnd_mps'};
for k = 1:numel(pos)
    v = E.(pos{k}); if ~(isscalar(v) && isfinite(v) && v > 0), error('ecuParams:positive', '%s must be a positive scalar.', pos{k}); end
end
if ~(isscalar(E.ecuDelay_s) && E.ecuDelay_s >= 0), error('ecuParams:delay', 'ecuDelay_s must be >= 0.'); end
if ~(isscalar(E.cutLevels) && E.cutLevels >= 0 && E.cutLevels == round(E.cutLevels)), error('ecuParams:levels', 'cutLevels must be a non-negative integer.'); end
if ~(E.cutMax > 0 && E.cutMax <= 1), error('ecuParams:cutMax', 'cutMax must lie in (0, 1].'); end
if ischar(E.launchCutFloor)
    if ~strcmpi(E.launchCutFloor, 'auto'), error('ecuParams:floor', 'launchCutFloor must be ''auto'' or a number in [0, cutMax].'); end
elseif ~(isscalar(E.launchCutFloor) && E.launchCutFloor >= 0 && E.launchCutFloor <= E.cutMax)
    error('ecuParams:floor', 'launchCutFloor must lie in [0, cutMax].');
end
if ~(isscalar(E.launchCalibration) && E.launchCalibration > 0), error('ecuParams:calibration', 'launchCalibration must be > 0.'); end
if ~any(strcmpi(E.slipSignal, {'max', 'mean'})), error('ecuParams:slipSignal', 'slipSignal must be ''max'' or ''mean''.'); end
if ~any(strcmpi(E.model, {'physics', 'constant'})), error('ecuParams:model', 'model must be ''physics'' or ''constant''.'); end
if xor(isempty(E.kp), isempty(E.ki)), error('ecuParams:gains', 'Give both kp and ki, or neither (auto gains).'); end
end
