function dl = driveline_params_default()
%DRIVELINE_PARAMS_DEFAULT CBR600RR 6-speed close-ratio gearbox + chain
% final drive, as commonly published for the 2003-2006 PC37/PC37A engine.
% The final drive ratio is the main knob FSAE teams change (smaller
% wheels + different top-speed/acceleration target than the donor
% motorcycle) -- override dl.final_drive for your own sprocket choice.

dl = struct();

dl.primary_reduction = 76/36;   % 2.111, PC37 gear primary (APE Race Parts 2005 CBR600RR sheet; MR002F uses the same).
                                % 15 Nov 2026: was 1.968 (81/41), not a PC37 value - ledger queue triage, L-S5-gearbox

dl.gear_ratios = [32/12, 31/16, 29/18, 31/22, 29/23, 28/24]; % 1st..6th, PC37 (2.667 1.938 1.611 1.409 1.261 1.167)
% was [2.750 2.000 1.632 1.381 1.208 1.083] until 15 Nov 2026: neither PC37 nor the 2007+ PC40 set (2.750 2.000
% 1.666 1.444 1.304 1.208); specs that set their own ratios (MR002F, MR002G) are unaffected

dl.final_drive = 4.00;   % chain final drive (stock ~2.687; teams typically go
                          % LONGER than stock because FSAE wheels (~9-10" loaded
                          % radius) are much smaller than the stock 17" motorcycle
                          % wheel, and the car doesn't need motorcycle top speed).
                          % PLACEHOLDER -- tune to your target top speed.

dl.driveline_efficiency = 0.90;  % chain + gearbox mechanical efficiency (placeholder)

dl.n_gears = numel(dl.gear_ratios);

% Engine-side rotating inertia (crank, clutch, primary, gearbox input),
% referred to the CRANKSHAFT. Reflected to the car through the current
% overall ratio as an equivalent mass I*(G/r)^2 -- e.g. 1st gear
% (G = 1.968*2.75*4.0 = 21.6): 0.006*(21.6/0.2286)^2 = 54 kg, 2nd 28 kg,
% 3rd 19 kg -- which is why the engine-limited part of 1st/2nd-gear
% acceleration is well below the no-inertia estimate. Ignored while the
% launch clutch is slipping (engine decoupled from the wheels).
% Added 2026-09-24 (solver code review finding L14); set 0 for the old model.
dl.crank_inertia_kgm2 = 0.006;   % kg*m^2 (PLACEHOLDER, 600cc I4 crank+clutch+gearbox ~0.004-0.010; measure/confirm)
dl.shiftCutInQSS = true;         % 25 Oct 2026: the QSS forward integration charges the cut at every upshift too (lapsim/forward_integration.m); false = the old instantaneous shifts
dl.shift_cut_s = 0.08;           % s of engine torque cut per gearshift (transient model; ~0.05-0.08 with a pneumatic/quick shifter, ~0.15 clutchless manual) PLACEHOLDER

%% Differential (driven-axle torque split between left/right wheels)
% Only matters when the car is simultaneously cornering AND accelerating
% (corner exit) -- see sim/accel_ax_limit.m and driveline/differential_axle_force.m
% for the physics. Three supported dl.diff_type values:
%   'open'   : equal torque to both wheels always -- the grippier (outside)
%              wheel can never get more torque than the less-grippy
%              (inside, load-transferred-off) wheel is already spinning
%              at, so axle capacity = 2 * min(FxL_max, FxR_max). This is
%              the WORST case for corner-exit traction, and the classic
%              reason an open-diff FSAE car struggles to put power down
%              at low-speed corner exits.
%   'locked' : (spool / welded diff) both wheels forced to the same
%              rotational speed, so axle capacity = FxL_max + FxR_max
%              (each wheel can be driven right up to its own limit).
%              BEST straight-line/corner-exit traction, at the cost of
%              extra tire scrub/understeer through the corner itself
%              (NOT modeled at this point-mass level).
%   'lsd'    : limited-slip differential (clutch-pack, Torsen, Drexler,
%              etc. -- the common FSAE choice). Can send MORE torque to
%              the grippier wheel than the less-grippy one is carrying,
%              up to a torque bias ratio (TBR): axle capacity =
%              Fx_lo + min(Fx_hi, TBR*Fx_lo). TBR=1 behaves like an open
%              diff; TBR->infinity behaves like a locked diff.
%
% REAL HARDWARE (2026-09-22): the team has confirmed a Drexler LSD,
% running with the Ohlins TTX25 MkII dampers (see
% vehicle/cane_creek_dbb225_springs.m for the spring side of that
% hardware note). A Drexler is a gear-type (cam/ramp) torque-sensing LSD,
% not the clutch-pack style the comment above defaults to -- mechanically
% different (preload + ramp-angle-set lockup instead of clutch-pack
% preload + plate count), but it is still well represented by this same
% TBR abstraction: Drexler's own literature quotes a locking/bias
% behavior in roughly the 2:1-4:1 range depending on which ramp-angle set
% is fitted (steeper ramps = more lockup = higher TBR), which is the same
% range the old generic clutch-pack placeholder assumed -- so the 'lsd'
% model and default below are being KEPT, not replaced, as a Drexler is a
% reasonable fit for this axle-capacity-only, quasi-steady-state
% abstraction. What this model does NOT capture, because it is not a
% clutch-pack-vs-Drexler distinction but a QSS-vs-transient one: (a) a
% Drexler's ramp angles are usually configured DIFFERENTLY for
% acceleration vs. deceleration (accel/decel ramps can differ), which
% this single scalar TBR cannot represent -- if that matters for your
% setup, this would need two TBR values (accel/decel) and a sign check on
% ax at the point of use in driveline/differential_axle_force.m; (b) any
% preload-driven behavior at very low torque (near-open-diff response
% right off zero throttle) is smoothed away by TBR's linear-in-Fx_lo
% form. TBR=3.0 is kept as the working default; replace with the actual
% ramp-angle-set's quoted TBR once the team picks one, and revisit (a)
% above if accel/decel asymmetry turns out to matter for corner-exit
% behavior.
dl.diff_type              = 'lsd';  % 'open' | 'locked' | 'lsd' | 'clutchpack' -- see the 8 Nov 2026 note below
dl.diff_torque_bias_ratio = 3.0;    % 'lsd' only: Drexler ramp-angle-dependent, typically ~2-4; placeholder pending ramp-angle spec

%% 8 Nov 2026 - clutch-pack (Salisbury / ramp) LSD model
% CORRECTION to the 2026-09-22 note above: the Drexler M-Diff Formula Student is a PLATE (clutch-pack) differential
% with ramp angles set separately for acceleration and deceleration and an adjustable spring preload (Drexler's own
% product text: "locking values can be adjusted individually ... separately for acceleration and deceleration",
% "adjustable spring preload"). diff_type = 'clutchpack' models exactly that (powertrain/driveline/lsdParams.m):
%   dT_max = Tpre + S(ramp) |Tin|,  S(sigma) = rampGain cot(sigma) (Gadola et al. 2021 eq 28 / 39)
% in BOTH solvers: the 7-DOF (stick / slip of the packs, transientDerivs.m) and the QSS (the diff STATE and its yaw
% moment at every (V, ay, ax), lsdQssAxle.m). Defaults: drive 45 deg / coast 60 deg ramps, 35 N m preload, rampGain
% 0.42 (Gadola's TB 2.45 at 45 deg) - PLACEHOLDERS until Drexler's ramp set / plate stack / measured breakaway torque
% are known; the optimiser's range is lsdSearchSpace.m. 'lsd' (TBR) stays the default until the MATLAB verification
% in VERIFY.md has run; then switch: dl.diff_type = 'clutchpack'.
dl.lsd = struct('rampDrive_deg', 45, 'rampCoast_deg', 60, 'preload_Nm', 35);   % the rest: lsdParams defaults
dl.cutKeepsFriction = false;        % true: an ignition-cut cylinder keeps its friction / pumping torque (transient model)

end
