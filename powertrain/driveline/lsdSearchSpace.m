function S = lsdSearchSpace(rWheel)
%LSDSEARCHSPACE Optimiser search space of the clutch-pack LSD setup, with the
% source of every bound (8 Nov 2026). For opt/designVariables.m / optimizeSetup.
%
% CONTRACT
%   S = lsdSearchSpace()            S = lsdSearchSpace(rWheel)
%   S : struct array, one per variable: .path (car field path), .lo, .hi, .default, .unit, .step (hardware
%       granularity, 0 = continuous), .source
% NOTES
%   - Ramp angles come in discrete hardware sets: search the continuous range to learn the sensitivity, then snap to the
%     ramps Drexler can supply for the M-Diff FS (not public - ask Drexler; the datasheet lists no ramp set).
%   - Preload: Gadola et al. 2021 used 80-400 N m on a GT3 diff whose input reached ~2800 N m (500 N m x 4th gear).
%     Scaled by the ratio of diff input torques - MR001 peak ~48 N m x 21.65 (1st) x 0.9 = ~935 N m, ratio 0.33 - that
%     is ~27-135 N m; the bound below is 0-170 N m (0: designjudges.com 'Differential effects' - a ramp diff 'may or
%     may not include additional preload'; 170: 1.25 x the scaled top). MEASURE the breakaway torque of the fitted
%     stack (designjudges sec 6.4).
%   - Coast ramp: Smith, Tune to Win ch 13 p 150 wants a diff that is OPEN on a trailing throttle (steep coast ramp,
%     towards 80 deg); Gadola used an aggressive overrun ramp to stabilise braking / turn-in - the optimiser decides,
%     with the stability gate (opt/) guarding the driver.
if nargin < 1, rWheel = []; end %#ok<NASGU>
L = lsdParams();
S = struct('path', {}, 'lo', {}, 'hi', {}, 'default', {}, 'unit', {}, 'step', {}, 'source', {});
S(end+1) = row('powertrain.driveline.lsd.rampDrive_deg', 30, 80, L.rampDrive_deg, 'deg', 0, ...
    'Gadola et al. 2021: 80 deg = virtually no locking, 30 deg = heavy locking');
S(end+1) = row('powertrain.driveline.lsd.rampCoast_deg', 30, 80, L.rampCoast_deg, 'deg', 0, ...
    'Gadola et al. 2021 (same range, set separately); Smith Tune to Win ch 13: open on the overrun');
S(end+1) = row('powertrain.driveline.lsd.preload_Nm', 0, 170, L.preload_Nm, 'N m', 0, ...
    'Gadola et al. 2021 GT3 80-400 N m scaled by diff input torque (MR001 ~935 / GT3 ~2800 N m); 0 allowed');
S(end+1) = row('powertrain.control.slipTarget', 0.08, 0.13, 0.10, '-', 0, ...
    'TC slip target: ~0.08 FS reference (Biswas & Yadav 2021) to just below the prior tyre peak 0.135');
end

function r = row(p, lo, hi, d, u, st, src)
r = struct('path', p, 'lo', lo, 'hi', hi, 'default', d, 'unit', u, 'step', st, 'source', src);
end
