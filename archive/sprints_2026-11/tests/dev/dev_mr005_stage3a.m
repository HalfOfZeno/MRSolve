% dev_mr005_stage3a (4 Nov 2026): MR005 STEP 3a - pick the corner solves WITH THEIR FRAME, export the CAD variables.
% 1. every front x rear combination of reports/MR005/solve_*.mat scored on the direct lap sim (tests/dev/mr005Score), gated on
%    feasibility and bump steer <= 0.10 deg RMS at both axles (toe is invisible to the QSS)
% 2. FRAME IN THE LOOP (MR004 lesson: its geometry-best pick lost 10 pts to its frame): EVERY combination gets its own frame
%    sized by the MR005 method (tests/dev/mr005Frame), in parallel, and is re-scored with it; the best total wins. Kerb
%    factors, fatigue spectrum and exchange rates: stage3ctx.mat (dev_mr005_ctx, the MR005 seed car).
% 3. CAD variables of the pick (MR005_variables.txt), rules on the exported frame, and the context the SKU sweep needs
%    (stage3a.mat). Same scorer as every benchmark car.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 stage 3a start %s\n', datestr(now));
car0 = carMR005(struct('geometry', false, 'frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
sv = struct(); dd = dir(fullfile(out, 'solve_*.mat'));
for q = 1:numel(dd)
    nmq = erase(erase(dd(q).name, 'solve_'), '.mat'); if ~startsWith(nmq, {'front_', 'rear_'}), continue, end
    s = load(fullfile(out, dd(q).name)); sv.(nmq) = s;
    fprintf('%-14s feasible %d gMax %.3g bumpSteer %.3f rollCamber %.3f toeLink %.2f\n', nmq, s.RR.feasible, s.RR.gMax, s.d1.bumpSteer, s.d1.rollCamber, s.d1.toeLinkRatio);
end
fF = fieldnames(sv); fronts = fF(startsWith(fF, 'front')); rears = fF(startsWith(fF, 'rear'));
pk = getenv('MR005_PICK'); if ~isempty(pk), pk = strsplit(pk, '+'); fronts = pk(1); rears = pk(2); end
% the frame context was computed during the corner solves (tests/dev/dev_mr005_ctx.m, on the MR005 seed car)
X0 = load(fullfile(out, 'stage3ctx.mat')); ctxF = X0.ctxF;
[ii, jj] = ndgrid(1:numel(fronts), 1:numel(rears)); ii = ii(:); jj = jj(:); nC = numel(ii);
pGeo = nan(nC, 1); pFr = pGeo; kg = pGeo; Kc = pGeo; nst = pGeo; Rq = cell(nC, 1);
try, if isempty(gcp('nocreate')), parpool('Processes', min(nC, 4)); end, catch ME, fprintf('no pool: %s\n', ME.message); end
hpF = cellfun(@(n) sv.(n).hp, fronts, 'UniformOutput', false); hpR = cellfun(@(n) sv.(n).hp, rears, 'UniformOutput', false);
parfor q = 1:nC
    warning('off', 'all');
    cq = mr005SetGeo(car0, hpF{ii(q)}, hpR{jj(q)});
    pGeo(q) = mr005Score(cq);
    vfq = fullfile(out, sprintf('pick_%d_variables.txt', q)); exportFrameVariables(cq, Ly.S, Ly.B, vfq);
    o = struct('score', @mr005Score, 'structure', ctxF.structure, 'FS', ctxF.FS, 'ppk', ctxF.ppk, 'ppK', ctxF.ppK);
    try
        [Rr, ~, pq] = mr005Frame(cq, vfq, o); pFr(q) = pq; kg(q) = Rr.mass_kg; Kc(q) = Rr.Kcar_NmPerDeg; nst(q) = numel(Rr.stuck); Rq{q} = Rr;
    catch err
        fprintf('frame %d failed: %s\n', q, err.message);
    end
end
G = table(fronts(ii), rears(jj), 'VariableNames', {'front', 'rear'});
G.feasible = arrayfun(@(q) sv.(fronts{ii(q)}).RR.feasible && sv.(rears{jj(q)}).RR.feasible, (1:nC)');
G.points = pGeo; G.framePts = pFr; G.tube_kg = kg; G.K = Kc; G.stuck = nst;
G.bumpSteerF = cellfun(@(n) sv.(n).d1.bumpSteer, G.front); G.bumpSteerR = cellfun(@(n) sv.(n).d1.bumpSteer, G.rear);
G.maxToeLinkRatio = arrayfun(@(q) max(sv.(fronts{ii(q)}).d1.toeLinkRatio, sv.(rears{jj(q)}).d1.toeLinkRatio), (1:nC)');
disp(G); writetable(G, fullfile(out, 'MR005_frame_pick.csv')); C = G; writetable(C, fullfile(out, 'MR005_corner_combos.csv'));
% gates before points: both corners feasible, bump steer <= 0.10 deg RMS at both axles (toe is invisible to the QSS)
okq = find(G.feasible & G.bumpSteerF <= 0.10 & G.bumpSteerR <= 0.10 & isfinite(G.framePts));
if isempty(okq), okq = find(G.feasible & isfinite(G.framePts)); warning('no combination under 0.10 deg bump steer'); end
if isempty(okq), okq = find(isfinite(G.framePts)); warning('no feasible combination - best infeasible'); end
[~, b] = max(G.framePts(okq)); iq = okq(b); Rbest = Rq{iq};
best = struct('f', G.front{iq}, 'r', G.rear{iq}, 'points', G.points(iq), 'framePts', G.framePts(iq));
fprintf('PICK (frame in the loop): %s + %s (geometry %.2f, with its frame %.2f, %.2f kg tubes)\n', best.f, best.r, best.points, best.framePts, G.tube_kg(iq));
hpFront = sv.(best.f).hp; hpRear = sv.(best.r).hp; variant = 'tray';
label = sprintf('MR005 designed geometry (%s + %s), %s', best.f, best.r, datestr(now, 'yyyy-mm-dd HH:MM'));
save(fullfile(out, 'MR005_geometry.mat'), 'hpFront', 'hpRear', 'label', 'variant');
km = cell(0, 3);
for nmc = {best.f, best.r}
    d = sv.(nmc{1}).d1; fn = fieldnames(d);
    for q = 1:numel(fn), if isnumeric(d.(fn{q})) && isscalar(d.(fn{q})), km(end + 1, :) = {nmc{1}, fn{q}, d.(fn{q})}; end, end %#ok<SAGROW>
    if isfield(sv.(nmc{1}), 'da1') && isstruct(sv.(nmc{1}).da1)
        da = sv.(nmc{1}).da1; fa = fieldnames(da);
        for q = 1:numel(fa), if isnumeric(da.(fa{q})) && isscalar(da.(fa{q})), km(end + 1, :) = {nmc{1}, ['actuation.' fa{q}], da.(fa{q})}; end, end %#ok<SAGROW>
    end
end
K = cell2table(km, 'VariableNames', {'corner', 'metric', 'value'}); writetable(K, fullfile(out, 'MR005_corner_metrics.csv'));
% ---- CAD export of the pick + rules on the exported frame ----
car5 = carMR005(struct('frame', false));
hf = car5.geometry.hpFront; lr = car5.structure.compliance.linkTube_mm(1) / 2; dr = car5.setup.damper.envelope.bodyR_mm;
ob = struct('p1', {hf.pushrod.inboardOnArm, hf.bellcrank.pivot, hf.bellcrank.pivot, hf.bellcrank.damperArmPoint0}, ...
            'p2', {hf.bellcrank.pushrodArmPoint0, hf.bellcrank.pushrodArmPoint0, hf.bellcrank.damperArmPoint0, hf.damper.chassisPoint}, 'r', {lr, lr, lr, dr});
RRu = checkFrameRules(Ly.S, struct('cockpitObstacles', ob)); disp(RRu.table(:, 1:6));
cr = checkRules(car5); disp(cr.table);
vf = fullfile(out, 'MR005_variables.txt'); X = exportFrameVariables(car5, Ly.S, Ly.B, vf); disp(X.tabs);
writetable(X.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}), fullfile(out, 'MR005_tab_lengths.csv'));
writetable(RRu.table, fullfile(out, 'MR005_frame_rules.csv'));
FM = frameMacroModel(vf); bad = FM.footCheck(FM.footCheck.cadFootToTube_mm > 1, :);
if ~isempty(bad), disp(bad); warning('MR005:footMismatch', '%d CAD tab feet are not on a frame tube', height(bad)); end
save(fullfile(out, 'stage3a.mat'), 'best', 'G', 'C', 'ctxF', 'vf', 'X', 'RRu', 'cr', 'Rbest', 'hpFront', 'hpRear');
fprintf('STAGE3A DONE %s\n', datestr(now));

function c = setGeo(c, hf, hr)
c.geometry.hpFront = hf; c.geometry.hpRear = hr;
c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
