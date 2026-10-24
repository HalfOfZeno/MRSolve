function [carOut, S] = stageSteering(car, opts)
%STAGESTEERING The steering stage of the whole-car optimizer (24 Oct 2026):
% the rack travel lock-to-lock (car.steering.rackTravel_mm) scanned over
% 0.9 : 0.1 : 1.5 handwheel turns x rackMmPerTurn, and the SMALLEST travel
% (= the fastest overall ratio) taken that (a) still reaches the 9 m
% hairpin of D.11.1.1.d within the lock (steeringSystem ratio.hairpinOk)
% and (b) keeps the handwheel torque at the cornering limit at or below
% opts.maxHandwheelTorque_Nm.
%
%   [carOut, S] = stageSteering(car, opts)
%     opts.fixed                 'steering.rackTravel_mm' held = the car kept
%     opts.steeringTurns         scan (default 0.9:0.1:1.5 turns)
%     opts.maxHandwheelTorque_Nm default 8 (a firm one-hand input; Smith
%                                ch. 3: light enough to feel the front tyres)
%   S.scan (table: turns, travel_mm, hairpinOk, torque_Nm, feasible), S.x0,
%   S.x (travel mm), S.turns, S.accepted, S.note, S.lines
%
% THIS IS A DESIGN PREFERENCE, NOT A LAP-TIME RESULT. The point-mass QSS
% lap sim does not steer - it cannot see steering lock, ratio or effort -
% so this stage is judged by its own physics (the hairpin reach from the
% solved steer sweep, the effort from the tyre aligning torque) and by the
% rule. Why "fastest that still works": Smith (Tune to Win, ch. 3) calls
% ~2 turns / 16:1 the slowest workable formula-car steering and says
% quicker is better as long as the driver can still be precise; FSAE
% practice sits at 0.9-1.5 turns. The effort cap is what stops "faster"
% from running away: a quicker rack is a shorter lever on the same kingpin
% torque.
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
st = car.steering;
mmPerTurn = getfield_or(st, 'rackMmPerTurn', 87.88);
turns = getfield_or(opts, 'steeringTurns', 0.9:0.1:1.5);
maxT = getfield_or(opts, 'maxHandwheelTorque_Nm', 8);
x0 = st.rackTravel_mm;
carOut = car;
S = struct('x0', x0, 'x', x0, 'turns', x0 / mmPerTurn, 'accepted', false, 'held', {{}}, 'note', '', 'lines', {{}});
if any(strcmp(F.paths, 'steering.rackTravel_mm'))
    S.held = {'steering.rackTravel_mm'}; S.note = 'held: steering.rackTravel_mm kept at the car''s value';
    S.lines = {['steering: ' S.note]}; return
end
% one solve at the LONGEST travel gives the outer-steer-vs-rack curve, the
% rack the hairpin needs and the effort (the effort does not depend on the
% travel: same kingpin torque, same mm per turn)
prog(0.1, 'Steering: hairpin reach and effort at the longest travel');
cMax = car; cMax.steering.rackTravel_mm = max(turns) * mmPerTurn;
if isfield(cMax, 'derived'), cMax = rmfield(cMax, 'derived'); end
try
    SS = steeringSystem(cMax);
catch ME
    S.note = ['steeringSystem failed: ' ME.message]; S.lines = {['steering: ' S.note]}; return
end
need_mm = SS.ratio.rackForHairpin_mm;              % NaN = not reachable even at the longest travel
torque = SS.effort.handwheelTorque_Nm;
travel = turns * mmPerTurn;
hairpinOk = isfinite(need_mm) & (travel / 2 >= need_mm - 1e-9);
feasible = hairpinOk & (torque <= maxT);
S.scan = table(turns(:), travel(:), hairpinOk(:), torque * ones(numel(turns), 1), feasible(:), ...
    'VariableNames', {'turns', 'travel_mm', 'hairpinOk', 'handwheelTorque_Nm', 'feasible'});
S.hairpinNeed_deg = SS.ratio.hairpinNeed_deg; S.rackForHairpin_mm = need_mm; S.handwheelTorque_Nm = torque;
if ~any(feasible)
    if torque > maxT
        S.note = sprintf('no travel in %.1f-%.1f turns is feasible: handwheel torque %.1f N m > %.1f cap (shorten the steering arm or accept the effort)', min(turns), max(turns), torque, maxT);
    else
        S.note = sprintf('no travel in %.1f-%.1f turns reaches the %.1f deg hairpin (D.11.1.1.d): the steering arm / tie-rod geometry limits the lock, not the rack', min(turns), max(turns), S.hairpinNeed_deg);
    end
    S.lines = {['steering: ' S.note ' - car kept']}; return
end
% the smallest feasible travel; confirm it with the suite's own check
cand = find(feasible(:))';
for k = cand
    prog(0.4 + 0.5 * (k - cand(1) + 1) / numel(cand), sprintf('Steering: confirming %.1f turns', turns(k)));
    c = car; c.steering.rackTravel_mm = travel(k);
    if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    try
        chk = steeringSystem(c);
        if chk.ratio.hairpinOk
            carOut = c; S.x = travel(k); S.turns = turns(k); S.accepted = true; S.system = chk; break
        end
    catch
    end
end
if S.accepted
    S.note = sprintf('fastest feasible: %.2f turns (%.1f mm), overall ratio %.1f:1, hairpin needs %.1f deg = %.0f mm of rack, handwheel %.1f N m at the limit; design preference (Smith ch. 3), not a lap-time quantity the QSS can see', ...
        S.turns, S.x, S.system.ratio.overall, S.hairpinNeed_deg, need_mm, torque);
else
    S.note = 'the scan looked feasible but the suite''s own check did not confirm any travel - car kept';
end
S.lines = {sprintf('steering: rack travel %.1f -> %.1f mm (%.2f -> %.2f turns); %s', x0, S.x, x0 / mmPerTurn, S.turns, S.note)};
end
