% st_solve3.m (script; SHADOW runs/_dev/steer; queue job e073) - steering-only re-solve, pass 3: the STEERING-ARM relaxation.
% Passes 1-2: Ackermann <= ~10 % at full lock; the TRO stops at Y ~555 on the suite's brake-stack row (uprightAxialMin: ball joints / steering arm inboard of the rotor).
% Pass 3 relaxes that row for the TRO only (rp.uprightAxialMin -> 25: arm up to Y 600) and adds the physical rule instead: past the disc plane - 8 mm the rod-end head
% must clear the 254 mm disc OD by 3 mm (r_TRO - 11.1 >= 130), with the head inside the Keizer r 154 (existing row) and the upright r <= rim - 20 (suite row).
clear st_eval; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); Z2 = load(fullfile(ST, 'st_solve2.mat')); v0 = [Z2.POL(1).TRI([1 3 2]) Z2.POL(1).TRO];
fid = fopen(fullfile(ST, 'st_solve3_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pm = @(t, m) say('%-34s Ack FL %6.1f %% (mean %5.1f) | bump RMS %.3f, toe@+30 %+.3f | tie %4.1f deg (off-axis %3.0f N) | clr %5.2f (%s) | keep-out %6.1f | head r %.1f ear r %.1f | TRO axial %.1f | suite viol %d | TRI %s TRO %s\n', ...
    t, m.ackFL, m.ackMean, m.bumpRMS, m.toe30, m.tie, m.offAxis_N, m.clr, m.clrName, m.ko, m.rHead, m.rEar, m.axialTRO, m.nViol, mat2str(m.TRI, 5), mat2str(m.TRO, 5));
[~, g00] = evaluateCornerR(STB.c0, setfield(STB.rp, 'tieRodAngleMax', 10)); STB.ng = numel(g00); say('suite uprightAxialMin %.2f mm; rim radius %.1f\n', STB.rp.uprightAxialMin, STB.c0.wheel.rimRadius);
fo2 = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 900, 'MaxIterations', 120, 'FiniteDifferenceStepSize', 1e-3, 'TypicalX', [130 300 150 120 550 340], 'ConstraintTolerance', 1e-3, 'StepTolerance', 1e-5);
lbV = [-199.72 + 33 240 134.75 v0(4) - 60 v0(5) - 30 v0(6) - 60]; ubV = [-122.72 380 164.75 v0(4) + 40 600 v0(6) + 40]; MX = struct([]);
TT = {'no relaxation, footwell >= 17 (r6.3e)', struct('koMargin', 17, 'tieMax', 10); 'no relaxation, footwell >= 10', struct('koMargin', 10, 'tieMax', 10); 'arm past the rotor, tie 10, fw 17', struct('koMargin', 17, 'tieMax', 10, 'axialMin', 25); ...
      'arm past the rotor, tie 12.5, fw 17', struct('koMargin', 17, 'tieMax', 12.5, 'axialMin', 25); 'arm past the rotor, tie 10, fw 0', struct('koMargin', 0, 'tieMax', 10, 'axialMin', 25)};
starts = {v0, [v0(1:4) 590 v0(6)], [v0(1:4) 590 v0(6) + 20]};
for k = 1:size(TT, 1)
    Ok = TT{k, 2}; best = [];
    for q = 1:numel(starts)
        v = fmincon(@(v) stAck(v, STB, Ok), starts{q}, [], [], [], [], lbV, ubV, @(v) stConB(v, STB, Ok), fo2);
        [J, cin, m] = st_eval(v, STB, Ok); m.feasible = max(cin) <= 1e-3 && m.bumpRMS <= 0.10 + 1e-3;
        if isempty(best) || (m.feasible > best.feasible) || (m.feasible == best.feasible && m.ackFL > best.ackFL), best = m; end
    end
    best.test = TT{k, 1}; best.J = NaN; MX = [MX best]; pm(sprintf('MAX-ACK %-28s %s', TT{k, 1}, fsb(best.feasible)), best); %#ok<AGROW>
    vb = [best.TRI([1 3 2]) best.TRO]; v = fmincon(@(v) stObj(v, STB, Ok), vb, [], [], [], [], lbV, ubV, @(v) stCon(v, STB, Ok), fo2);
    [J, cin, m] = st_eval(v, STB, Ok); m.feasible = max(cin) <= 1e-3; m.J = J; pm(sprintf('  balanced (J) %-22s %s J %.2f', TT{k, 1}, fsb(m.feasible), J), m); m.test = [TT{k, 1} ' balanced']; MX = [MX m]; %#ok<AGROW>
end
save(fullfile(ST, 'st_solve3.mat'), 'MX'); fclose(fid);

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
