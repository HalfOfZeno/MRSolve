function u = tractionUtil(veh, V)
%TRACTIONUTIL Fraction of the driven axle's longitudinal tyre budget that is
% actually used when the car is TRACTION-limited (2 Nov 2026, Gap Analysis
% item 7: traction and launch control on the MaxxECU).
%
%   u = tractionUtil(veh, V)     V in m/s (vector); u in (0, 1]
%   reads veh.car.powertrain.control (defaults below; absent = u = 1, the
%   suite's old ideal-slip assumption, so every earlier result is unchanged):
%     .tc        true: traction control on (ignition retard / cut to a slip target)
%     .launch    true: launch control on
%     .utilDriver   0.90  driver alone holding the slip peak on corner exit
%     .utilTC       0.97  closed-loop slip control
%     .utilLaunchDriver 0.85  clutch-and-throttle launch by the driver
%     .utilLaunch   0.97  launch control (rpm hold + slip target)
%     .launchEnd_mps  8   speed below which the launch values apply
%     .model     'physics' (default since 8 Nov 2026, TC on: tcQssUtil.m) | 'constant' (the values above)
%                          (end of the clutch-slip / first-gear phase)
% The values are ENGINEERING ESTIMATES (PLACEHOLDER) until logged: a
% slip-controlled tyre sits on its mu-slip peak; a driver oscillates around
% it (wheelspin, then lift) and loses a few to ~15 % of the peak; launch is
% the hardest case (Milliken RCVD ch. 2 - the mu-slip curve; the SETC2007
% student study cited in the Gap Analysis: ignition-retard control beat fuel
% cut and lowered driver workload). Control does NOT enlarge the traction
% circle - it only lets the car use more of it - so u <= 1 always.
% Calibrate: log the 75 m with LC on/off and wheel speeds; fit u so the
% QSS 75 m matches each.
u = ones(size(V));
car = getfield_or(veh, 'car', struct());
pw = getfield_or(car, 'powertrain', struct());
ctl = getfield_or(pw, 'control', []);
if isempty(ctl), return; end
tc = getfield_or(ctl, 'tc', true); lc = getfield_or(ctl, 'launch', true);
% 8 Nov 2026: with TC on, the 'physics' model (default) derives the utilisation from the ECU's latency, cut
% granularity and the tyre's slip curve (powertrain/control/tcQssUtil.m); .model = 'constant' keeps the constants
if tc && strcmpi(getfield_or(ctl, 'model', 'physics'), 'physics')
    u = tcQssUtil(veh, V);
    if ~lc                                                % no launch control: the driver launches (clutch + throttle)
        u(V < getfield_or(ctl, 'launchEnd_mps', 8)) = getfield_or(ctl, 'utilLaunchDriver', 0.85);
    end
    return
end
uRun = ternary(tc, getfield_or(ctl, 'utilTC', 0.97), getfield_or(ctl, 'utilDriver', 0.90));
uL = ternary(lc, getfield_or(ctl, 'utilLaunch', 0.97), getfield_or(ctl, 'utilLaunchDriver', 0.85));
vL = getfield_or(ctl, 'launchEnd_mps', 8);
u(:) = uRun;
u(V < vL) = uL;
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
