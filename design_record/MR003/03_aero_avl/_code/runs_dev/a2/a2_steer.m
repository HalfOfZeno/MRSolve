% a2_steer.m (script; 21 Nov 2026, SHADOW runs/_dev/a2; queue job) - ergonomics r1 package A2, STEERING feasibility with the rack ~158 mm forward (TRI X ~-284, Z 308).
% Front corner, wishbones and F05C actuation unchanged (A2 keeps the front hoop and everything ahead). st_eval rows + tie rod to the front rocker r1 / pushrod / wishbone legs
% >= 3 mm over heave -30..+30 x the full rack travel (lock 120 deg handwheel = 33.9 mm per side, NARRco 101.65 mm/rev). The r6.3d footwell capsules and the
% pedal-box row do not apply to A2 (new pose / new pedal box): rack-to-feet clearance is the ergonomics r1 value (56.8 mm, static).
clear st_eval; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); A2D = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\a2';
fid = fopen(fullfile(A2D, 'a2_steer_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pm = @(t, m) say('%-40s Ack FL %6.1f %% | bump RMS %.3f, toe@+30 %+.3f | tie %4.1f deg (off-axis %3.0f N of 934) | frame clr %5.2f (%s) | rocker / links clr %5.2f (%s) | head r %.1f | outer lock %.2f (need %.2f) | suite viol %d | TRI %s TRO %s\n', ...
    t, m.ackFL, m.bumpRMS, m.toe30, m.tie, m.offAxis_N, m.clr, m.clrName, m.rkClr, m.rkName, m.rHead, m.outer, STB.rp.hairpinOuterSteer, m.nViol, mat2str(m.TRI, 5), mat2str(m.TRO, 5));
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00);
say('A2 steering: rack travel %.2f mm (%.1f deg handwheel at 101.65 mm/rev)\n', STB.rp.rackTravel, STB.rp.rackTravel / 2 / 101.65 * 360);
v0 = [STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer]; vA = v0; vA(1) = -284;
O = @(tm) struct('koMargin', -1e3, 'pedal', false, 'tmpl', true, 'tieMax', tm, 'rkClr', 3);
[~, ~, m] = st_eval(v0, STB, O(10)); pm('r6.3e as issued', m);
[~, ~, m] = st_eval(vA, STB, O(10)); pm('A2 as proposed (rack X -284, TRO as r6.3e)', m);
fo = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 700, 'MaxIterations', 90, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [280 300 150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-6);
lb = [-300 270 134.75 v0(4) - 60 v0(5) - 30 v0(6) - 60]; ub = [-268 345 164.75 v0(4) + 40 v0(5) + 15 v0(6) + 60];
starts = {vA, [vA(1:3) v0(4) - 30 v0(5) v0(6)], [vA(1:3) v0(4) - 30 v0(5) v0(6) + 30], [vA(1:3) v0(4) - 50 v0(5) - 10 v0(6) - 20]};
% (1) smallest achievable tie-rod angle (the NARRco limit is 10 deg) with bump steer <= 0.15 deg RMS and every other row
R = struct([]);
for q = 1:numel(starts)
    Oq = O(90); v = fmincon(@(v) a2Tie(v, STB, Oq), starts{q}, [], [], [], [], lb, ub, @(v) a2ConB(v, STB, Oq, 0.15), fo);
    [J, cin, m] = st_eval(v, STB, Oq); m.feasible = max(cin) <= 1e-3 && m.bumpRMS <= 0.15 + 1e-3; m.J = J; m.test = sprintf('min tie angle, start %d', q); R = [R m]; %#ok<AGROW>
    pm(sprintf('MIN-TIE start %d %s', q, a2F(m.feasible)), m);
end
% (2) balanced objective (Ackermann 70, bump steer, tie above 5) at tie-rod limits 10 / 15 / 20 / 25 deg
for tm = [10 15 20 25]
    best = [];
    for q = 1:numel(starts)
        Oq = O(tm); v = fmincon(@(v) a2Obj(v, STB, Oq), starts{q}, [], [], [], [], lb, ub, @(v) a2Con(v, STB, Oq), fo);
        [J, cin, m] = st_eval(v, STB, Oq); m.feasible = max(cin) <= 1e-3; m.J = J; m.test = sprintf('balanced, tie <= %g', tm);
        if isempty(best) || (m.feasible > best.feasible) || (m.feasible == best.feasible && J < best.J), best = m; end
    end
    R = [R best]; pm(sprintf('BALANCED tie <= %g %s J %.2f', tm, a2F(best.feasible), best.J), best); %#ok<AGROW>
end
save(fullfile(A2D, 'a2_steer.mat'), 'R'); fclose(fid);

function s = a2F(b)
if b, s = 'FEAS'; else, s = 'infe'; end
end
function J = a2Obj(v, B, O)
[J, ~] = a2C(v, B, O);
end
function [c, ceq] = a2Con(v, B, O)
[~, c] = a2C(v, B, O); ceq = [];
end
function J = a2Tie(v, B, O)
[~, ~, m] = a2C(v, B, O); if ~m.ok, J = 1e3; else, J = m.tie; end
end
function [c, ceq] = a2ConB(v, B, O, bs)
[~, c, m] = a2C(v, B, O); if m.ok, c = [c; m.bumpRMS - bs]; else, c = [c; 1e3]; end; ceq = [];
end
function [J, c, m] = a2C(v, B, O)
persistent lv lJ lc lm lO
if ~isempty(lv) && isequal(lv, v) && isequal(lO, O), J = lJ; c = lc; m = lm; return, end
[J, c, m] = st_eval(v, B, O); if ~isfinite(J), J = 1e3; end; c(~isfinite(c)) = 1e3; lv = v; lJ = J; lc = c; lm = m; lO = O;
end
