function [Fx_wheel, rpm_used, gear_used, is_slipping] = wheel_force_at_speed(V, ep, dl, r_wheel)
%WHEEL_FORCE_AT_SPEED Max available driving force at the (driven) wheels
% for vehicle speed(s) V [m/s], assuming a quasi-steady, optimally
% -shifted driver: every gear whose resulting engine RPM lies within
% [min_usable_rpm, redline_rpm] is a legal candidate, and the one giving
% the largest wheel force is selected (this is what an idealized driver
% chasing minimum lap time would do).
%
%   Fx_wheel : max propulsive force at the driven wheels [N] (already
%              includes driveline efficiency losses)
%   rpm_used, gear_used : the engine RPM / gear that produced it
%   is_slipping : true where the launch-phase clutch slip is active (the
%              engine is then decoupled from wheel speed, so its rotating
%              inertia does not load the car -- used by sim/solve_ax_limits.m)
%
% Vectorized over V.

% VECTORIZED 2026-09-24 (solver code review, efficiency): the engine torque
% curve is evaluated ONCE for every (speed, gear) candidate instead of up to
% n_gears+2 scalar calls per speed. engine_torque_restricted.m can be
% expensive (the restricted-dyno path re-reads its CSV on every call), so
% this cut build_ggv.m's time by ~10x with identical results. Selection
% logic is unchanged: launch branch -> best legal gear -> out-of-range
% fallbacks, as documented below.

sz = size(V);
V  = V(:);
n  = numel(V);
nG = dl.n_gears;
G  = gear_total_ratio(1:nG, dl);                  % 1 x nG overall ratios
eta = dl.driveline_efficiency;

rpm_all = rpm_from_speed(V, 1:nG, dl, r_wheel);   % n x nG natural engine rpm per gear (V is a column)
legal   = rpm_all >= ep.min_usable_rpm & rpm_all <= ep.redline_rpm;
% 16 Nov 2026 (intake / exhaust rev B, D11): a FIXED-UPSHIFT driver. ep.upshift_rpm caps the rpm of every gear but the
% top one (the top gear still runs to the limiter). Absent / inf = the optimal-shift driver (unchanged).
if isfield(ep, 'upshift_rpm') && ~isempty(ep.upshift_rpm) && isfinite(ep.upshift_rpm) && nG > 1
    legal(:, 1:nG-1) = legal(:, 1:nG-1) & rpm_all(:, 1:nG-1) <= ep.upshift_rpm;
end

% ---- one torque evaluation for every candidate operating point ----
has_launch = isfield(ep, 'launch_rpm') && ~isempty(ep.launch_rpm);
rpm_q = rpm_all(:);
if has_launch, rpm_q = [rpm_q; ep.launch_rpm]; end
rpm_q = [rpm_q; max(rpm_all(:, 1), ep.idle_rpm)];
T_q = engine_torque_cached(rpm_q, ep);        % tabulated once per engine (see that file)
T_all = reshape(T_q(1:n*nG), n, nG);
k0 = n*nG;
if has_launch, T_launch = T_q(k0 + 1); k0 = k0 + 1; end
T_idle1 = T_q(k0 + 1 : end);  T_idle1 = T_idle1(:);

% ---- normal gear search: best legal gear (first one on ties) ----
F_all = T_all .* G * eta / r_wheel;
F_all(~legal) = -inf;
[Fx_wheel, gear_used] = max(F_all, [], 2);
rpm_used = rpm_all(sub2ind([n nG], (1:n)', gear_used));

% ---- no legal gear: too fast (tallest gear at redline) or too slow ----
% (a) V too LOW for any gear to reach min_usable_rpm -> 1st gear at its
%     lowest usable rpm; unreachable with a sane launch_rpm > min_usable_rpm
%     (the launch branch catches it first), kept as a defensive fallback.
% (b) V too HIGH for even the tallest gear to stay under redline -> the
%     REV LIMITER cuts the engine: zero thrust, so the car cannot
%     accelerate past its redline speed in top gear (it may still be going
%     that fast, e.g. arriving from a descent in a GPS track). CHANGED
%     2026-09-24 (review R1-L8): this used to hand out full redline torque
%     in top gear at any speed, which a shorter final drive (GUI override)
%     turned into a car that out-accelerated its own rev limiter. rpm is
%     reported as redline, gear as the top gear.
none = ~any(legal, 2);
tooFast = none & rpm_all(:, nG) > ep.redline_rpm;
tooSlow = none & ~tooFast;
gear_used(tooFast) = nG;  rpm_used(tooFast) = ep.redline_rpm;
Fx_wheel(tooFast)  = 0;                              % rev limiter
gear_used(tooSlow) = 1;   rpm_used(tooSlow) = max(rpm_all(tooSlow, 1), ep.idle_rpm);
Fx_wheel(tooSlow)  = T_idle1(tooSlow) * G(1) * eta / r_wheel;

% ---- launch phase (rule D.9 Acceleration, added 2026-09-23) ----
% Below the speed at which 1st gear's NATURAL (no-slip) rpm reaches
% ep.launch_rpm, a real driver holds the engine at that fixed, high-torque
% rpm via clutch slip rather than letting engine rpm sag toward idle. A
% slipping friction clutch loaded to its capacity transmits torque set by
% the ENGINE-side rpm, independent of the slip speed, so wheel force is the
% launch-rpm torque through 1st gear. At the synchronisation point the
% launch branch and the gear search agree exactly (both evaluate launch_rpm)
% -- PROVIDED ep.launch_rpm > ep.min_usable_rpm (build_vehicle.m warns).
% 2026-09-24 (solver code review L13): slip only where it gives MORE torque
% than engaging 1st gear at its natural rpm (a manual launch_rpm above the
% torque peak would otherwise force a torque loss).
is_slipping = false(n, 1);
if has_launch
    rpm1 = rpm_all(:, 1);
    T_nat = -inf(n, 1);
    ok1 = rpm1 >= ep.min_usable_rpm;
    T_nat(ok1) = T_all(ok1, 1);
    is_slipping = rpm1 < ep.launch_rpm & T_launch >= T_nat;
    gear_used(is_slipping) = 1;
    rpm_used(is_slipping)  = ep.launch_rpm;
    Fx_wheel(is_slipping)  = T_launch * G(1) * eta / r_wheel;
end

Fx_wheel    = reshape(Fx_wheel, sz);
rpm_used    = reshape(rpm_used, sz);
gear_used   = reshape(gear_used, sz);
is_slipping = reshape(is_slipping, sz);

end
