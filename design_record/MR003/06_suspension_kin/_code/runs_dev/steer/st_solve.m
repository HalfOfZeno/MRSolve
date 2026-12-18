% st_solve.m (script; SHADOW runs/_dev/steer; queue job e065) - steering-only re-solve, SOLVE job: per rack cell (X, Z fixed) fmincon over [TRI_Y, TRO xyz];
% then a free polish (rack X / Z free) from the best two cells; then the relaxation tests. Objective (st_eval): Ackermann at full lock 70 % (band 60-80),
% bump steer RMS over +-25 mm, tie-rod angle above 5 deg; constraints: every evaluateCornerR row (wishbones fixed), NARRco tie-rod angle <= 10 deg,
% tie rod 3 mm from the r6.3e tubes (RK / RS follow the rack), rod-end head r <= 154 (Keizer 159 - 5), template plane, pedal box, footwell keep-out >= opt.koMargin.
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); Z0 = load(fullfile(ST, 'st_seed.mat')); v0 = Z0.v0; fid = fopen(fullfile(ST, 'st_solve_report.txt'), 'w');
say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pm = @(t, m) say('%-30s Ack FL %6.1f %% | bump RMS %.3f deg, toe@+30 %+.3f | tie %4.1f deg (off-axis %3.0f N) | clr %5.2f (%s) | keep-out %6.1f (%s) | head r %.1f ear r %.1f | tmpl %+.1f pedal %+.1f | suite viol %d | TRI %s TRO %s\n', ...
    t, m.ackFL, m.bumpRMS, m.toe30, m.tie, m.offAxis_N, m.clr, m.clrName, m.ko, m.koName, m.rHead, m.rEar, m.tmpl, m.pedal, m.nViol, mat2str(m.TRI, 5), mat2str(m.TRO, 5));
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00); fprintf('suite rows %d\n', STB.ng);
O1 = struct('koMargin', 0);   % main set: footwell keep-out as a no-contact row (the r6.3e rack is already 21 mm inside the 25 mm margin: cockpit r0)
fo = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 140, 'MaxIterations', 25, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-4);
lbW = [134.75 v0(4) - 40 v0(5) - 30 v0(6) - 40]; ubW = [164.75 v0(4) + 40 v0(5) + 12 v0(6) + 40];
CX = [-185 -165 -145 -135 -125.9712]; CZ = [270 308.0666 340]; RES = struct([]);
for ix = 1:numel(CX), for iz = 1:numel(CZ)
    t0 = tic; fx = @(w) [CX(ix) CZ(iz) w]; w0 = v0(3:6);
    [w, fv, ef] = fmincon(@(w) stObj(fx(w), STB, O1), w0, [], [], [], [], lbW, ubW, @(w) stCon(fx(w), STB, O1), fo);
    [J, cin, m] = st_eval(fx(w), STB, O1); m.J = J; m.feasible = max(cin) <= 1e-3; m.cmax = max(cin); m.exitflag = ef; m.rackX = CX(ix); m.rackZ = CZ(iz); RES = [RES m]; %#ok<AGROW>
    pm(sprintf('cell X %.0f Z %.0f %s J %.2f (%.0f s)', CX(ix), CZ(iz), fsb(m.feasible), J, toc(t0)), m);
end, end
save(fullfile(ST, 'st_solve.mat'), 'RES');
% free polish from the best two feasible cells
ok = find([RES.feasible]); [~, o] = sort([RES(ok).J]); best = ok(o(1:min(2, numel(ok)))); lbV = [-199.72 + 33 240 lbW]; ubV = [-122.72 380 ubW]; POL = struct([]);
fo2 = optimoptions(fo, 'MaxFunctionEvaluations', 220, 'TypicalX', [130 300 150 120 550 340]);
for b = best
    v1 = [RES(b).TRI([1 3 2]) RES(b).TRO]; [v, fv, ef] = fmincon(@(v) stObj(v, STB, O1), v1, [], [], [], [], lbV, ubV, @(v) stCon(v, STB, O1), fo2);
    [J, cin, m] = st_eval(v, STB, O1); m.J = J; m.feasible = max(cin) <= 1e-3; m.cmax = max(cin); POL = [POL m]; %#ok<AGROW>
    pm(sprintf('POLISH from X %.0f Z %.0f %s J %.2f', RES(b).rackX, RES(b).rackZ, fsb(m.feasible), J), m);
end
% relaxation tests on the best polished point: (a) strict footwell 25 mm, (b) tie-rod angle 15 deg (above the NARRco 10 deg), (c) no pedal-box row (rack over the box), (d) Ackermann target 100 %
if ~isempty(POL)
    [~, ib] = min([POL.J]); vb = [POL(ib).TRI([1 3 2]) POL(ib).TRO]; TT = {'strict footwell 25', struct('koMargin', 25); 'tie <= 15 deg', struct('koMargin', 0, 'tieMax', 15); 'no pedal-box row', struct('koMargin', 0, 'pedal', false); 'Ackermann target 100', struct('koMargin', 0, 'ackT', 100); 'Ackermann target 40', struct('koMargin', 0, 'ackT', 40)};
    REL = struct([]);
    for k = 1:size(TT, 1)
        Ok = TT{k, 2}; [v, ~, ef] = fmincon(@(v) stObj(v, STB, Ok), vb, [], [], [], [], [-199.72 + 33 220 lbW] - [0 0 0 0 0 0], [-122.72 420 ubW], @(v) stCon(v, STB, Ok), fo2);
        [J, cin, m] = st_eval(v, STB, Ok); m.J = J; m.feasible = max(cin) <= 1e-3; m.cmax = max(cin); m.test = TT{k, 1}; REL = [REL m]; %#ok<AGROW>
        pm(sprintf('RELAX %-18s %s J %.2f', TT{k, 1}, fsb(m.feasible), J), m);
    end
    save(fullfile(ST, 'st_solve.mat'), 'RES', 'POL', 'REL');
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
function [J, c] = stCache(v, B, O)
persistent lv lJ lc lO
if ~isempty(lv) && isequal(lv, v) && isequal(lO, O), J = lJ; c = lc; return, end
[J, c] = st_eval(v, B, O); if ~isfinite(J), J = 1e3; end; c(~isfinite(c)) = 1e3; lv = v; lJ = J; lc = c; lO = O;
end
