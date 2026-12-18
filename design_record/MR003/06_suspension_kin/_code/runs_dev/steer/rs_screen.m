% rs_screen.m (script; 21 Nov 2026, SHADOW runs/_dev/steer) - REAR-STEER rack study on r6.3e (lead request): rack BEHIND the front axle, tie rods / steering arm behind the axle.
% (0) sign check: evaluateCornerR lock rows (outer / inner / steerSense) vs an independent Ackermann from solveTravelR toe at +-rack (inner wheel assigned by the turn
%     direction, toe > 0 = toe-in ASSUMED), at the r6.3e front-steer point and at its mirror behind the axle.
% (1) grid of rack stations X {60 110 160 210} x Z {190 280 470 560}: fmincon (balanced J of st_eval) over TRI Y / TRO with the rack fixed; rows = suite corner rows,
%     tie <= 10 (NARRco), tie-rod clr >= 3 (frame tubes), rocker / pushrod / wishbone legs >= 3, rim head r <= 154; template / pedal / old footwell rows OFF.
% (2) per cell: T 4.2.1 band (indicative 350 x 350 template, lower obstacle 162.8 at X -100 -> 205.8 at the FH X 144.7 (rules audit r2 R8), upper 680 at the FH / 529 at
%     X -100 [A: no front-steer column]); NARRco envelope about the axis Z -19 .. +43 (clamps / pinion); column from the wheel point (240, 0, 605), 20 deg tilt, one UJ
%     100 mm down the column then a straight shaft to the pinion top (pinion axis rotated onto the shaft): UJ angle; shaft r 10 and the rack solids against the ergonomics r2
%     capsules (E90_M95 target, B_M95 / B_F5 fallback) with margin 25 (lead), via fwCheck (rack solids shifted with the rack).
clear st_eval fwCheck; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); OUTS = fullfile(ST, 'issue');
fid = fopen(fullfile(OUTS, 'rs_screen_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00); rt = STB.rp.rackTravel;
O = struct('koMargin', -1e3, 'tieMax', 10, 'tmpl', false, 'pedal', false, 'rkClr', 3, 'ackT', 70);
v0 = [STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer]; vM = v0; vM([1 4]) = -v0([1 4]);
% (0) sign check
for t = {'r6.3e front-steer', v0; 'mirror behind the axle', vM}'
    [ai, d] = ackIndep(t{2}, STB, rt); [~, ~, m] = st_eval(t{2}, STB, O);
    say('SIGN %-26s evaluateCornerR: outer %.2f inner %.2f steerSense %s -> Ack %.1f %% | independent (toe-in +): +rack %s turn, inner %.2f outer %.2f -> Ack %.1f %% (magnitude-based %.1f %%) | bump %.3f tie %.1f\n', ...
        t{1}, d.outerLock, d.innerLock, mat2str(d.steerSense), m.ackFL, ai.turn, ai.inner, ai.outer, ai.ack, ai.ackMag, m.bumpRMS, m.tie);
end
% (1) grid
fo = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 500, 'MaxIterations', 70, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [130 300 150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-5);
XS = [60 110 160 210]; ZS = [190 280 470 560]; R = struct([]); capsF = fullfile(ST, 'MR003_footwell_capsules_r2.csv'); W = [240 0 605]; cd_ = [-cosd(20) 0 -sind(20)];
say('\nGRID (rack fixed; TRI Y 134.75-164.75, TRO X 30-140, Y 500-575, Z 170-400):\n');
for x = XS
    for z = ZS
        lb = [x z 134.75 30 500 170]; ub = [x z 164.75 140 575 400]; best = [];
        for s0 = {[x z 144.75 112.9 548.8 max(170, min(400, z + 30))], [x z 150 90 545 260], [x z 150 110 550 200]}
            vq = fmincon(@(v) stObj(v, STB, O), s0{1}, [], [], [], [], lb, ub, @(v) stCon(v, STB, O), fo); [J, cq, m] = st_eval(vq, STB, O);
            if ~m.ok, continue, end; m.feas = max(cq) <= 1e-3; m.J = J; m.v = vq;
            if isempty(best) || m.feas > best.feas || (m.feas == best.feas && J < best.J), best = m; end
        end
        if isempty(best), say('  X %4d Z %4d: corner solve failed\n', x, z); continue, end
        ai = ackIndep(best.v, STB, rt);
        % T 4.2.1 band at the rack station (only X -100 .. 152 is on the template path)
        L = interp1([-100 144.7], [162.8 205.8], min(max(x, -100), 144.7)); U = interp1([-100 144.7], [529 680], min(max(x, -100), 144.7)); zb = z - 19; zt = z + 43;
        onPath = x >= -100 && x <= 152; tOK = ~onPath || (zb - 5 >= L + 350) || (zt + 5 + 350 <= U);   % template fits under the rack, or over it
        % column: UJ 100 mm down the column, shaft to the pinion top
        J1 = W + 100 * cd_; Pn = [x 0 z + 43]; sd = (Pn - J1) / norm(Pn - J1); uj = acosd(min(1, cd_ * sd'));
        FWr = fwCheck(best.v, STB, capsF); e90 = min(FWr.clearance_mm(strcmp(FWr.pose, 'E90_M95') & ~startsWith(FWr.part, 'frame'))); bM = min(FWr.clearance_mm(~strcmp(FWr.pose, 'E90_M95') & ~startsWith(FWr.part, 'frame')));
        C = readtable(capsF, 'TextType', 'char'); sh = inf; shB = inf;
        for k = 1:height(C), dd = segsegL(J1, Pn, [C.x1(k) C.y1(k) C.z1(k)], [C.x2(k) C.y2(k) C.z2(k)]) - 10 - max(C.r1_mm(k), C.r2_mm(k)) - C.margin_mm(k); if startsWith(C.id{k}, 'E90'), sh = min(sh, dd); else, shB = min(shB, dd); end, end
        say('  X %4d Z %4d %s J %6.1f | Ack %5.1f %% (indep %5.1f) bump %.3f tie %4.1f clr %5.1f (%s) rk %5.1f (%s) head r %.0f | TRO %s TRI Y %.1f | T4.2.1 %s | UJ %4.1f deg | caps (margin 10, +15 for 25): rack E90 %6.1f B %6.1f, shaft E90 %6.1f B %6.1f\n', ...
            x, z, fsb(best.feas), best.J, best.ackFL, ai.ack, best.bumpRMS, best.tie, best.clr, best.clrName, best.rkClr, best.rkName, best.rHead, mat2str(round(best.TRO, 1)), best.TRI(2), lgs(tOK), uj, e90, bM, sh, shB);
        R(end + 1).x = x; R(end).z = z; R(end).m = best; R(end).ackI = ai.ack; R(end).t421 = tOK; R(end).uj = uj; R(end).fwE90 = e90; R(end).fwB = bM; R(end).shE90 = sh; R(end).shB = shB; %#ok<SAGROW>
    end
end
ok = arrayfun(@(r) r.m.feas && r.t421 && min(r.fwB, r.shB) >= 15 && r.uj <= 35, R); say('\ncells passing corner rows + T 4.2.1 + fallback capsules (>= 25 incl. margin) + UJ <= 35: %d of %d\n', nnz(ok), numel(R));
okE = arrayfun(@(r) r.m.feas && r.t421 && min(r.fwE90, r.shE90) >= 15 && r.uj <= 35, R); say('cells passing with the E90 target pose: %d\n', nnz(okE));
save(fullfile(OUTS, 'rs_screen.mat'), 'R', 'ok', 'okE'); fclose(fid);

function [a, d] = ackIndep(v, B, rt)
c = B.c0; c.tie.inner = [v(1) v(3) v(2)]; c.tie.outer = v(4:6); [d, ~] = evaluateCornerR(c, setfield(B.rp, 'tieRodAngleMax', 10));
S = solveTravelR(c, 0, [-rt / 2 rt / 2]); mk = cornerMetricsR(c, S); tL = mk.toe(:)'; tm = tL(2); tp = tL(1);   % left-wheel toe at +rack / -rack
dL = tm; dR = -tp;                         % right wheel at +rack = mirror of the left wheel at -rack
if dL > 0, a.turn = 'right'; inner = abs(dR); outer = abs(dL); else, a.turn = 'left'; inner = abs(dL); outer = abs(dR); end   % left-wheel toe-in => right turn
ideal = atand(1 ./ (cotd(outer) - B.rp.trackFront / B.rp.wheelbase)); a.inner = inner; a.outer = outer; a.ack = 100 * (inner - outer) / (ideal - outer);
o2 = min(abs([dL dR])); i2 = max(abs([dL dR])); id2 = atand(1 ./ (cotd(o2) - B.rp.trackFront / B.rp.wheelbase)); a.ackMag = 100 * (i2 - o2) / (id2 - o2);
end
function s = fsb(b)
if b, s = 'FEAS'; else, s = 'infe'; end
end
function s = lgs(b)
if b, s = 'ok'; else, s = 'BLOCKS'; end
end
function J = stObj(v, B, O)
[J, ~] = stCache(v, B, O);
end
function [c, ceq] = stCon(v, B, O)
[~, c] = stCache(v, B, O); ceq = [];
end
function [J, c, m] = stCache(v, B, O)
persistent lv lJ lc lm lO
if ~isempty(lv) && isequal(lv, v) && isequal(lO, O), J = lJ; c = lc; m = lm; return, end
[J, c, m] = st_eval(v, B, O); if ~isfinite(J), J = 1e3; end; c(~isfinite(c)) = 1e3; lv = v; lJ = J; lc = c; lm = m; lO = O;
end
function d = segsegL(p1, q1, p2, q2)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1'; e = d2 * d2'; f = d2 * r'; cc = d1 * r'; b = d1 * d2'; den = a * e - b * b;
if den ~= 0, s = min(max((b * f - cc * e) / den, 0), 1); else, s = 0; end
t = (b * s + f) / e; if t < 0, t = 0; s = min(max(-cc / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - cc) / a, 0), 1); end
d = norm((p1 + d1 * s) - (p2 + d2 * t));
end
