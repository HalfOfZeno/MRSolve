function [carOut, S] = stageBrakes(car, opts)
%STAGEBRAKES The brake-hardware stage of the whole-car optimizer (24 Oct
% 2026): master-cylinder bore and pedal ratio scanned on the T.3.1.2.c lock
% margin (rules/checkRules.m rows 'T.3.1.2.c': hardware force over tyre
% capacity at the V = 0 limit-braking state, front and rear) - both margins
% must stay >= opts.brakeMarginPct (5 %) at the maximum pedal force - and
% then on the pedal force the driver needs to lock the harder axle.
%
%   [carOut, S] = stageBrakes(car, opts)
%     opts.fixed            'brakes.MCBore_in' / 'brakes.pedalRatio' held
%     opts.brakeBores       MC bores scanned, in (default [0.625 0.700 0.750 0.812 0.875])
%     opts.brakeRatios      pedal ratios (default 4:0.5:6)
%     opts.brakeMarginPct   lock margin floor on both axles (default 5)
%     opts.brakeLockForce_N the pedal force the driver should need to lock
%                           (default 450 N: a firm push that can be
%                           modulated, Smith ch. 2 - 0 = simply the smallest)
%   S.scan (table), S.x0 / S.x ([bore ratio]), S.lockForce_N, S.margins
%   (front / rear %), S.accepted, S.note, S.lines
%
% NO LAP-TIME EFFECT. The QSS brakes at the tyre limit whenever the
% hardware can reach it (build_ggv's brake_lock_margin), so once both
% margins are positive the lap time is the same for every bore / ratio;
% the choice is the driver's: the hardware force scales as
% pedalRatio / bore^2 (brakes/brake_torque_capacity.m), so a small bore or
% a long pedal lowers the lock force but lengthens the pedal travel (more
% fluid per unit pressure) - hence a TARGET lock force rather than the
% minimum. The margins are scaled analytically from one checkRules call
% (the chain is linear in pedalRatio / bore^2 at a fixed balance-bar split;
% exact while the margins are positive, i.e. the tyre sets the limit-
% braking state), and the chosen pair is confirmed with a second call.
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
b = car.brakes;
bores = getfield_or(opts, 'brakeBores', [0.625 0.700 0.750 0.812 0.875]);
ratios = getfield_or(opts, 'brakeRatios', 4:0.5:6);
marginMin = getfield_or(opts, 'brakeMarginPct', 5);
target = getfield_or(opts, 'brakeLockForce_N', 450);
held = {};
if any(strcmp(F.paths, 'brakes.MCBore_in')), bores = b.MCBore_in; held{end+1} = 'brakes.MCBore_in'; end
if any(strcmp(F.paths, 'brakes.pedalRatio')), ratios = b.pedalRatio; held{end+1} = 'brakes.pedalRatio'; end
x0 = [b.MCBore_in, b.pedalRatio];
carOut = car;
S = struct('x0', x0, 'x', x0, 'held', {held}, 'accepted', false, 'note', '', 'lines', {{}});
if isscalar(bores) && isscalar(ratios) && numel(held) == 2
    S.note = 'held: bore and pedal ratio kept'; S.lines = {['brakes: ' S.note]}; return
end
prog(0.1, 'Brakes: lock margins of the current hardware');
[mF0, mR0] = margins(car);
if ~isfinite(mF0) || ~isfinite(mR0)
    S.note = 'checkRules gave no T.3.1.2.c rows - car kept'; S.lines = {['brakes: ' S.note]}; return
end
Fmax = b.pedalForceMax_N;
rows = cell(0, 7);
for i = 1:numel(bores)
    for j = 1:numel(ratios)
        s = (ratios(j) / b.pedalRatio) * (b.MCBore_in / bores(i))^2;     % hardware force scale
        mF = 100 * ((1 + mF0 / 100) * s - 1); mR = 100 * ((1 + mR0 / 100) * s - 1);
        feas = mF >= marginMin && mR >= marginMin;
        Flock = Fmax / (1 + min(mF, mR) / 100);                           % pedal force to lock the harder axle
        if target > 0, score = abs(Flock - target); else, score = Flock; end
        rows(end+1, :) = {bores(i), ratios(j), mF, mR, feas, Flock, score}; %#ok<AGROW>
    end
end
S.scan = cell2table(rows, 'VariableNames', {'MCBore_in', 'pedalRatio', 'marginFront_pct', 'marginRear_pct', 'feasible', 'lockForce_N', 'score'});
S.margins0 = [mF0, mR0];
feas = S.scan.feasible;
if ~any(feas)
    S.note = sprintf('no bore / ratio pair in the scan gives >= %.0f %% lock margin on both axles (current %.0f / %.0f %%); a bigger rotor, more pad mu or more pedal force is needed - car kept', marginMin, mF0, mR0);
    S.lines = {['brakes: ' S.note]}; return
end
sc = S.scan.score; sc(~feas) = Inf;
[~, ib] = min(sc);
x = [S.scan.MCBore_in(ib), S.scan.pedalRatio(ib)];
c = car; c.brakes.MCBore_in = x(1); c.brakes.pedalRatio = x(2);
prog(0.7, sprintf('Brakes: confirming bore %.3f in, ratio %.1f', x(1), x(2)));
[mF1, mR1] = margins(c);
S.x = x; S.margins = [mF1, mR1]; S.lockForce_N = S.scan.lockForce_N(ib);
S.accepted = isfinite(mF1) && isfinite(mR1) && mF1 >= marginMin && mR1 >= marginMin;
if S.accepted
    carOut = c;
    S.note = sprintf('bore %.3f -> %.3f in, pedal ratio %.1f -> %.1f: lock margins %.0f / %.0f -> %.0f / %.0f %% (T.3.1.2.c, floor %.0f %%), lock pedal force %.0f N (target %.0f); no lap-time effect - a driver / pedal-travel choice', ...
        x0(1), x(1), x0(2), x(2), mF0, mR0, mF1, mR1, marginMin, S.lockForce_N, target);
else
    S.note = sprintf('the confirming checkRules call disagreed with the analytic scaling (%.0f / %.0f %%) - car kept', mF1, mR1);
end
S.lines = {['brakes: ' S.note]};
end

function [mF, mR] = margins(car)
mF = NaN; mR = NaN;
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
rep = checkRules(car);
rows = rep.rows(strcmp({rep.rows.rule}, 'T.3.1.2.c'));
for k = 1:numel(rows)
    if startsWith(rows(k).name, 'Front'), mF = rows(k).value; elseif startsWith(rows(k).name, 'Rear'), mR = rows(k).value; end
end
end
