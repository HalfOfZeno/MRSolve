function ggv = applyDriverSkill(ggv, skill)
%APPLYDRIVERSKILL Scale the G-G-V envelope by the fraction of it the driver
% actually uses (car.driver.skill, 24 Oct 2026). The QSS solver assumes a
% perfect driver who sits on the envelope at every node; a real driver
% leaves a margin at the TYRE limits - a 0.95 driver carries 95 % of the
% lateral limit through the apex and brakes at 95 % of the limit. Full
% throttle on a straight takes no skill, so the forward-acceleration limit
% (engine / traction, solve_ax_limits.m) is left alone. Lap time scales
% roughly with 1/sqrt(skill) in the grip-limited parts of a lap.
%
%   ggv = applyDriverSkill(ggv, skill)      skill in (0, 1]; 1 = no change
%
% Scales ay_max, ax_brake_max and the same quantities of the simultaneous
% (V, ay) surface (ay_max_pure, ax_brake), so apex speeds, braking points
% and the brake utilisation stay mutually consistent. Called by build_ggv.m
% when veh.car.driver.skill < 1, so every consumer of the envelope (events,
% sweeps, optimizers, the transient driver's target speeds) sees the same
% driver.
if nargin < 2 || isempty(skill) || skill >= 1, return; end
if skill <= 0, error('applyDriverSkill:skill', 'car.driver.skill must be in (0, 1], got %g.', skill); end
ggv.ay_max = ggv.ay_max * skill;
ggv.ax_brake_max = ggv.ax_brake_max * skill;
if isfield(ggv, 'surface') && ~isempty(ggv.surface)
    S = ggv.surface;
    if isfield(S, 'ay_max_pure'), S.ay_max_pure = S.ay_max_pure * skill; end
    if isfield(S, 'ax_brake'), S.ax_brake = S.ax_brake * skill; end
    ggv.surface = S;
end
ggv.driverSkill = skill;
end
