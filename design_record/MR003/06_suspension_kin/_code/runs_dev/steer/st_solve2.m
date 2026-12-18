% st_solve2.m (script; SHADOW runs/_dev/steer; queue job e069) - steering-only re-solve, SOLVE pass 2.
% Pass 1 (e067) held the TRO within +12 mm outboard of the r6.3e point; Ackermann of a FRONT-steer arm needs the TRO outboard of the kingpin line, so pass 2
% opens the TRO box to the upright design space (r1: Y <= 576 = disc / bell zone r >= 82 outboard of dy 41.2, minus 2; rod-end head r <= 154 by row),
% uses 3 starts per cell (r6.3e TRO, TRO Y 570, TRO Y 570 Z -30), more iterations, then a free polish, relaxation tests, and a MAX-ACKERMANN pass
% (maximise full-lock Ackermann subject to bump steer RMS <= 0.10 deg and every row) at tie-rod limits 10 / 12.5 / 15 / 20 deg.
clear st_eval; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); Z0 = load(fullfile(ST, 'st_seed.mat')); v0 = Z0.v0; fid = fopen(fullfile(ST, 'st_solve2_report.txt'), 'w');
say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pm = @(t, m) say('%-34s Ack FL %6.1f %% (mean %5.1f) | bump RMS %.3f deg, toe@+30 %+.3f | tie %4.1f deg (off-axis %3.0f N of 934) | clr %5.2f (%s) | keep-out %6.1f (%s) | head r %.1f ear r %.1f | tmpl %+.1f pedal %+.1f | suite viol %d | trail %.1f scrub %.1f | TRI %s TRO %s\n', ...
    t, m.ackFL, m.ackMean, m.bumpRMS, m.toe30, m.tie, m.offAxis_N, m.clr, m.clrName, m.ko, m.koName, m.rHead, m.rEar, m.tmpl, m.pedal, m.nViol, m.trail, m.scrub, mat2str(m.TRI, 5), mat2str(m.TRO, 5));
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00);
O1 = struct('koMargin', 0);
fo = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 450, 'MaxIterations', 70, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-5, 'OptimalityTolerance', 1e-4);
lbW = [134.75 v0(4) - 60 v0(5) - 30 v0(6) - 60]; ubW = [164.75 v0(4) + 40 576 v0(6) + 40];
CX = [-165 -145 -122.72]; CZ = [270 290 308.0666]; RES = struct([]);
starts = {v0(3:6), [v0(3) v0(4) 570 v0(6)], [v0(3) v0(4) 570 v0(6) - 30]};
for ix = 1:numel(CX), for iz = 1:numel(CZ)
    fx = @(w) [CX(ix) CZ(iz) w]; bm = []; t0 = tic;
    for q = 1:numel(starts)
        w = fmincon(@(w) stObj(fx(w), STB, O1), starts{q}, [], [], [], [], lbW, ubW, @(w) stCon(fx(w), STB, O1), fo);
        [J, cin, m] = st_eval(fx(w), STB, O1); m.J = J; m.feasible = max(cin) <= 1e-3; m.cmax = max(cin);
        if isempty(bm) || (m.feasible > bm.feasible) || (m.feasible == bm.feasible && J < bm.J), bm = m; end
    end
    bm.rackX = CX(ix); bm.rackZ = CZ(iz); RES = [RES bm]; %#ok<AGROW>
    pm(sprintf('cell X %.0f Z %.0f %s J %.2f (%.0f s)', CX(ix), CZ(iz), fsb(bm.feasible), bm.J, toc(t0)), bm);
end, end
save(fullfile(ST, 'st_solve2.mat'), 'RES');
ok = find([RES.feasible]); [~, o] = sort([RES(ok).J]); best = ok(o(1:min(3, numel(ok)))); lbV = [-199.72 + 33 240 lbW]; ubV = [-122.72 380 ubW]; POL = struct([]);
fo2 = optimoptions(fo, 'MaxFunctionEvaluations', 700, 'MaxIterations', 100, 'TypicalX', [130 300 150 120 550 340]);
for b = best
    v1 = [RES(b).TRI([1 3 2]) RES(b).TRO]; v = fmincon(@(v) stObj(v, STB, O1), v1, [], [], [], [], lbV, ubV, @(v) stCon(v, STB, O1), fo2);
    [J, cin, m] = st_eval(v, STB, O1); m.J = J; m.feasible = max(cin) <= 1e-3; m.cmax = max(cin); m.from = [RES(b).rackX RES(b).rackZ]; POL = [POL m]; %#ok<AGROW>
    pm(sprintf('POLISH from X %.0f Z %.0f %s J %.2f', RES(b).rackX, RES(b).rackZ, fsb(m.feasible), J), m);
end
save(fullfile(ST, 'st_solve2.mat'), 'RES', 'POL');
% max-Ackermann pass (objective -Ackermann; bump steer RMS <= 0.10 deg as a row) at several tie-rod limits, and with the strict 25 mm footwell margin
if ~isempty(POL)
    [~, ib] = min([POL.J]); vb = [POL(ib).TRI([1 3 2]) POL(ib).TRO]; MX = struct([]);
    TT = {'tie 10 (NARRco max)', struct('koMargin', 0, 'tieMax', 10); 'tie 12.5', struct('koMargin', 0, 'tieMax', 12.5); 'tie 15', struct('koMargin', 0, 'tieMax', 15); 'tie 20', struct('koMargin', 0, 'tieMax', 20); ...
          'tie 10 + footwell 25', struct('koMargin', 25, 'tieMax', 10); 'tie 10, no pedal-box row', struct('koMargin', 0, 'tieMax', 10, 'pedal', false)};
    for k = 1:size(TT, 1)
        Ok = TT{k, 2}; ubX = ubV; if isfield(Ok, 'pedal') && ~Ok.pedal, ubX(2) = 420; end
        v = fmincon(@(v) stAck(v, STB, Ok), vb, [], [], [], [], lbV, ubX, @(v) stConB(v, STB, Ok), fo2);
        [J, cin, m] = st_eval(v, STB, Ok); m.J = J; m.feasible = max(cin) <= 1e-3 && m.bumpRMS <= 0.10 + 1e-3; m.cmax = max(cin); m.test = TT{k, 1}; MX = [MX m]; %#ok<AGROW>
        pm(sprintf('MAX-ACK %-24s %s', TT{k, 1}, fsb(m.feasible)), m);
    end
    save(fullfile(ST, 'st_solve2.mat'), 'RES', 'POL', 'MX');
end
fclose(fid);

function s = fsb(b)
if b, s = 'FEAS'; else, s = 'infe'; end
end
function J = stObj(v, B, O)
[J, ~] = stCache(v, B, O);
end
function [c, ceq] = stCon(v, B, O)
[~, c] = stCache(v, B, O); ceq = [];
end
function J = stAck(v, B, O)
[~, ~, m] = stCache(v, B, O); if ~m.ok, J = 1e3; else, J = -m.ackFL / 10; end
end
function [c, ceq] = stConB(v, B, O)
[~, c, m] = stCache(v, B, O); if m.ok, c = [c; m.bumpRMS - 0.10]; else, c = [c; 1e3]; end; ceq = [];
end
function [J, c, m] = stCache(v, B, O)
persistent lv lJ lc lm lO
if ~isempty(lv) && isequal(lv, v) && isequal(lO, O), J = lJ; c = lc; m = lm; return, end
[J, c, m] = st_eval(v, B, O); if ~isfinite(J), J = 1e3; end; c(~isfinite(c)) = 1e3; lv = v; lJ = J; lc = c; lm = m; lO = O;
end
