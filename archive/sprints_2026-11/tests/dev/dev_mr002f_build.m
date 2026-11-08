% dev_mr002f_build (5 Nov 2026, MR002F): pick the from-scratch corners on FS points, build the stations ON the pickups
% (the frame follows the suspension), fix the FS 2027 rows, size the frame at RULE MINIMUM only, write the CAD package.
%  stations: MR002E's variable file is the base (CAD macros rev D read it unchanged); the corners were solved with each
%    host tube at its MR002E line (FH_Y 191.5, MH_Y / POST_Y 255, front-bay rails 190.5) so every tab is in [17.1 23] by
%    construction - the tab feet are written on those lines; Main Hoop lean 8.0 deg (team); bulkhead forward to clear the
%    team pedal box by 25 mm (FS T 3.20.1)
%  rules: checkFrameRules (FS 2027) on the stations; the three MR002E failures get the smallest station moves that pass:
%    helmet (FS T 4.3.1.a) -> Main Hoop bend / brace height up; steering-wheel rim vs FH (packaging, +4 build tol) -> wheel
%    rearward; heel vs lower FBHS (packaging) -> bulkhead bottom down
%  frame: every member at its FS T 3.2.1 / FSAE F.3.2.1 rule-minimum size (A 1.0 x 0.095, B 1.0 x 0.065, C 1.0 x 0.049;
%    D only for a bent USIS - none here); mount / non-structural members at C (they carry pickups). Beam-FE K is reported
%    as INFORMATION only (stiffening / gussets after the CAD FEA, team decision)
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F'); od = fullfile(out, 'CAD'); if ~isfolder(od), mkdir(od); end
fprintf('MR002F build start %s\n', datestr(now));
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
testMode = strcmp(getenv('MR002F_TEST'), '1');   % station / rules / frame dry run on MR002E's own corners
if testMode, car = car0; pts = NaN; P = NaN; Fs = struct('name', 'MR002E'); Rs = Fs; iF = 1; iR = 1; b = 1;
else
% 5 Nov: fronts solved before the rack box are invalid (*_rackInPedalBox); generic and seeded ('car') fronts both count
Fs = dir(fullfile(out, 'solve_front_*_r*.mat')); Fs = Fs(~contains({Fs.name}, 'rackInPedalBox'));
Rs = dir(fullfile(out, 'solve_rear_*_r*.mat'));
% env MR002F_FRONTS / MR002F_REARS (regexp on the file names): limit the scored pool (one mr005fScore is 10-20 min)
if ~isempty(getenv('MR002F_FRONTS')), Fs = Fs(~cellfun(@isempty, regexp({Fs.name}, getenv('MR002F_FRONTS')))); end
if ~isempty(getenv('MR002F_REARS')), Rs = Rs(~cellfun(@isempty, regexp({Rs.name}, getenv('MR002F_REARS')))); end
[iF, iR] = ndgrid(1:numel(Fs), 1:numel(Rs)); iF = iF(:); iR = iR(:); n = numel(iF);
hF = arrayfun(@(k) load(fullfile(out, Fs(k).name), 'hp', 'RR', 'd1'), 1:numel(Fs));   % common fields (later files add 'bd')
bend = arrayfun(@(k) getfield_or(load(fullfile(out, Fs(k).name)), 'bd', 0), 1:numel(Fs))';   % cranked front rear-leg offset, mm (0 = straight)
hR = arrayfun(@(k) load(fullfile(out, Rs(k).name)), 1:numel(Rs));
feas = arrayfun(@(i) hF(iF(i)).RR.feasible && hR(iR(i)).RR.feasible, 1:n)';
P = nan(n, 1); HF = {hF(iF).hp}; HR = {hR(iR).hp};
% scores cached by dev_mr002f_score (score_<front>__<rear>.mat) are reused; only the missing pairs are scored here
for i = 1:n
    [~, nf] = fileparts(Fs(iF(i)).name); [~, nr] = fileparts(Rs(iR(i)).name); sc = fullfile(out, sprintf('score_%s__%s.mat', nf, nr));
    if isfile(sc), Sc = load(sc, 'P'); P(i) = Sc.P; end
end
% env MR002F_SKIPSCORE = 1 (5 Nov): package now, points later (dev_mr002f_score / the frame re-score fill them in) -
% one trim-solve score is ~25-30 min and nothing in the CAD files depends on it
skipScore = strcmp(getenv('MR002F_SKIPSCORE'), '1');
miss = find(isnan(P)); if skipScore, miss = []; end; Pm = nan(numel(miss), 1);
if numel(miss) > 1, try, p = gcp('nocreate'); if isempty(p), parpool('Processes', min(4, numel(miss))); end, catch, end, end
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];   % MR002E wheel rates (car/matchSprings)
parfor j = 1:numel(miss), Pm(j) = mr005fScore(matchSprings(mr005fSetFront(car0, HF{miss(j)}, HR{miss(j)}), kw)); end
P(miss) = Pm;
for i = 1:n, fprintf('%-28s + %-28s feasible %d  %.2f FS pts\n', Fs(iF(i)).name, Rs(iR(i)).name, feas(i), P(i)); end
% 5 Nov (team): Ackermann must sit in its band (opt/kinematicTargets [50 100] %, solver tolerance 5) - fronts outside it
% only win when no front is inside
% 5 Nov (team): straight legs preferred, Ackermann >= 30 % (Veneri & Massaro 2020: FSAE baseline ~32 %, small lap effect)
ack = arrayfun(@(k) hF(k).d1.ackermann, 1:numel(hF))'; ackErr = max(30 - ack, 0) + max(ack - 105, 0);
for k = 1:numel(hF), fprintf('%-30s crank %g mm, Ackermann %.1f %%, roll camber %.3f, RC %.1f, trail %.1f, caster %.2f, scrub %.1f\n', Fs(k).name, bend(k), ack(k), hF(k).d1.rollCamber, hF(k).d1.rcHeight, hF(k).d1.trail, hF(k).d1.caster, hF(k).d1.scrub); end
ackBad = ackErr(iF) > min(ackErr) + 1e-6;
[~, o] = sortrows([~feas, ackBad, bend(iF) > 0, -P]); b = o(1);   % team: straight legs for the package, cranked = comparison
[car, spr] = matchSprings(mr005fSetFront(car0, HF{b}, HR{b}), kw); pts = P(b);
fprintf('springs %s lb/in, wheel rates %s N/mm (MR002E %s), MR %s\n', mat2str(round(spr.springLbIn)), mat2str(round(spr.wheelRate_Npmm, 1)), mat2str(round(kw, 1)), mat2str(round(spr.motionRatio, 3)));
fprintf('PICK %s + %s: %.2f FS pts (MR002E on the same scorer: 365.63)\n', Fs(iF(b)).name, Rs(iR(b)).name, pts);
end
% ---- stations on the pickups: MR002E variables + new hardpoints + tab feet on the host lines ----
V0 = readVars(fullfile(out, 'MR002E_variables.txt'));
X = exportFrameVariables(car, frameStations(frameBaseMR002E(), struct()), frameBaseMR002E(), fullfile(tempdir, 'mr002f_hp.txt'));
V = V0; vv = X.vars;
for k = 1:size(vv, 1)
    nm = vv{k, 1};
    if ~isempty(regexp(nm, '^(F|R)(LBJO|LFAI|LRAI|UBJO|UFAI|URAI|WC|PRO|BCP|BCAX|BCPR|BCDA|DCP|RP1|RP2)_[XYZ]$|^(TRO|TRI|TRAX|RTLO|RTLI|RTLAX|RDSI)_[XYZ]$', 'once')), V.(nm) = vv{k, 2}; end
end
Bl = frameBaseMR002E(); Bl.mh.lean = 8; Sl = frameStations(Bl, struct()); V.MH_Y = Sl.mh.y; V.POST_Y = Sl.post.y;   % FS 2027 widths (T 4.1.1 + engine bay), as the rear solve
r = V.TUBE_OD / 2; tabMid = 20;                                    % [17.1 23] window centre
host = {'FLRAI', V.FH_Y; 'FURAI', V.FH_Y; 'FLFAI', 190.5; 'FUFAI', 190.5; 'RLFAI', V.MH_Y; 'RUFAI', V.MH_Y; 'RLRAI', V.POST_Y; 'RURAI', V.POST_Y};
for k = 1:size(host, 1), nm = host{k, 1}; V.([nm '_TFX']) = V.([nm '_X']); V.([nm '_TFY']) = host{k, 2}; V.([nm '_TFZ']) = V.([nm '_Z']); end
% toe link, rack, rockers, dampers: their posts / laterals are placed FOR them (tube centreline mid-window from the pickup)
V.RTLI_TFX = V.RTLI_X; V.RTLI_TFY = V.RTLI_Y - (tabMid + r); V.RTLI_TFZ = V.RTLI_Z;
V.TRI_TFX = V.TRI_X - (tabMid + r); V.TRI_TFY = V.TRI_Y; V.TRI_TFZ = V.TRI_Z; V.RACK_LAT_X = V.TRI_TFX; V.RACK_LAT_Z = V.TRI_Z;
for nm = {'FBCP', 'FRP1', 'FRP2', 'FDCP'}, V.([nm{1} '_TFX']) = V.([nm{1} '_X']); V.([nm{1} '_TFY']) = V.([nm{1} '_Y']); V.([nm{1} '_TFZ']) = V.([nm{1} '_Z']) + tabMid + r; end
for nm = {'RBCP', 'RDCP'}, if isfield(V, [nm{1} '_X']), V.([nm{1} '_TFX']) = V.([nm{1} '_X']); V.([nm{1} '_TFY']) = V.([nm{1} '_Y']); V.([nm{1} '_TFZ']) = V.([nm{1} '_Z']) + tabMid + r; end, end
% team pedal box envelope for the macro packaging sketch (PEDAL_*), at the Percy toe (mr005FrameBase().pedalBox)
pb0 = mr005FrameBase().pedalBox; V.PEDAL_X0 = V.DRV_TOE_X - pb0.depth - pb0.oversize; V.PEDAL_X1 = V.DRV_TOE_X + pb0.oversize; V.PEDAL_Y = pb0.width / 2 + pb0.oversize; V.PEDAL_Z0 = V.DRV_FOOT_Z; V.PEDAL_Z1 = V.DRV_FOOT_Z + pb0.height + pb0.oversize;
V.MH_LEAN = 8.0;
% ---- FS 2027 rows on the stations, with the smallest moves that pass ----
B = frameBaseMR002E(); B.mh.lean = 8.0; B.mh.x = B.mh.x + 3.5; V.MH_X = B.mh.x; pb = mr005FrameBase().pedalBox; moves = {};
S = buildS(B, V); bhx = min(S.bh.x, S.driver.toe(1) - pb.depth - pb.oversize - 25 - r);
if bhx < S.bh.x, moves{end + 1} = sprintf('bulkhead X %.1f -> %.1f (FS T 3.20.1: team pedal box + 25 mm)', S.bh.x, bhx); B.bh.x = bhx; V.BH_X = bhx; end
for it = 1:40
    S = buildS(B, V); R = checkFrameRules(S); f = R.table(~R.table.pass, :);
    if isempty(f), break, end
    c = f.check{1};
    if contains(c, 'Helmet'), B.mh.zBend = B.mh.zBend + 2; B.mh.braceZ = B.mh.braceZ + 2; moves{end + 1} = 'Main Hoop bend / brace +2 mm (helmet, FS T 4.3.1.a)'; %#ok<AGROW>
    elseif contains(c, 'rim behind'), B.sw.top(1) = B.sw.top(1) + 1; B.sw.bot(1) = B.sw.bot(1) + 1; moves{end + 1} = 'steering wheel +1 mm rearward (rim vs FH)'; %#ok<AGROW>
    elseif contains(c, 'Heel'), B.bh.z0 = B.bh.z0 - 1; moves{end + 1} = 'bulkhead bottom -1 mm (heel vs lower FBHS)'; %#ok<AGROW>
    elseif contains(c, 'HR pad'), B.mh.x = B.mh.x + 0.5; V.MH_X = B.mh.x; moves{end + 1} = 'Main Hoop base +0.5 mm rearward (head-restraint room, FS T 5.7.2/3; inside the +-2 mm pickup box)'; %#ok<AGROW>
    elseif contains(c, 'Shoulder belt'), B.harnessZ = B.harnessZ + 1; B.mh.zTaper = B.mh.zTaper + 1; moves{end + 1} = 'shoulder-harness bar / MH taper +1 mm (strap tangent, FS T 5.5.5)'; %#ok<AGROW>
    else, fprintf('unhandled rule row: %s (%s)\n', c, f.rule{1}); break, end
end
[um, ~, ic] = unique(moves, 'stable'); cnt = accumarray(ic(:), 1);
fprintf('station moves: %s\n', strjoin(arrayfun(@(k) sprintf('%s x%d', um{k}, cnt(k)), 1:numel(um), 'UniformOutput', false), '; '));
fprintf('FS 2027 frame rules: %d of %d rows fail\n', R.nFailed, height(R.table)); if R.nFailed, disp(R.table(~R.table.pass, :)); end
V.MH_ZTAPER = B.mh.zTaper; V.PAD_T = X.vars{strcmp(X.vars(:, 1), 'PAD_T'), 2};   % 5 Nov: was MR002E's FSAE 38; exportFrameVariables gives FS T 5.7.2 40
V.MH_ZBEND = B.mh.zBend; V.MH_BRACE_Z = B.mh.braceZ; V.BH_Z0 = B.bh.z0; V.SW_TOP_X = B.sw.top(1); V.SW_BOT_X = B.sw.bot(1);
vf = fullfile(od, 'MR002F_variables.txt'); writeVars(vf, V);
% ---- tabs (hole to tube surface) ----
% 5 Nov 2026: measured on the tubes frameMacroModel builds (cad/frameTabCheck). The old table measured to the written
% feet above, which pass by construction even where no tube is (RTLI inside its post, RBCP plane off the post).
TB = frameTabCheck(frameMacroModel(V), V); TB.in_17p1_23 = TB.in_window; disp(TB); writetable(TB, fullfile(od, 'MR002F_tabs.csv'));
% ---- rule-minimum frame ----
FM = frameMacroModel(vf); M = FM.members; kgm = @(d, t) 7.87e-3 * pi * (d - t) * t;   % AISI 1020 DOM (tubeCatalogue), kg/m
sz = struct('A', {{'1.000x0.095', 25.4, 2.413}}, 'B', {{'1.000x0.065', 25.4, 1.651}}, 'C', {{'1.000x0.049', 25.4, 1.245}}, 'NS', {{'1.000x0.049', 25.4, 1.245}});
sku = repmat({''}, height(M), 1); kg = zeros(height(M), 1);
for k = 1:height(M), c = M.ruleClass{k}; if isfield(sz, c), s = sz.(c); sku{k} = s{1}; kg(k) = M.length_mm(k) / 1000 * kgm(s{2}, s{3}); end, end
TM = [M(:, {'name', 'role', 'ruleClass', 'length_mm'}), table(sku, round(kg, 3), 'VariableNames', {'sku', 'mass_kg'})];
writetable(TM, fullfile(od, 'MR002F_tube_schedule.csv')); mF = sum(kg);
G = groupsummary(TM(~cellfun(@isempty, TM.sku), :), 'sku', 'sum', {'length_mm', 'mass_kg'}); disp(G); writetable(G, fullfile(od, 'MR002F_tube_order.csv'));
K = NaN; try, T0 = frameTorsionFE(S); K = T0.K_NmPerDeg; catch, end
fprintf('FRAME rule-minimum: %.2f kg tubes in %d sizes, beam-FE K %.0f N m/deg (information only)\n', mF, height(G), K);
% ---- re-score with the rule-minimum frame mass ----
i0 = find(contains({car.mass.components.name}, 'Chassis frame'), 1); cF = car;
cF.mass.components(i0).mass_kg = cF.mass.components(i0).mass_kg + (mF - 29.73); cF = carRederiveTotals(cF); if isfield(cF, 'derived'), cF = rmfield(cF, 'derived'); end
pF = NaN; if ~testMode && ~strcmp(getenv('MR002F_SKIPSCORE'), '1'), pF = mr005fScore(cF); end; MP = massProperties(cF);
fprintf('MR002F with its rule-minimum frame: %.2f FS pts, %.1f kg car, %.1f %% front, CG %.0f mm\n', pF, MP.total_kg, 100 * MP.frontFraction, 1000 * MP.cgHeight_m);
writetable(R.table, fullfile(od, 'MR002F_frame_rules.csv'));

S1 = struct('points', pF, 'pointsBeforeFrame', pts, 'frame_kg', mF, 'sizes', height(G), 'K_info', K, 'rulesFailed', R.nFailed, ...
    'tabsOut', nnz(~TB.in_17p1_23), 'moves', {um'}, 'front', Fs(iF(b)).name, 'rear', Rs(iR(b)).name, 'mass_kg', MP.total_kg, 'frontFrac', MP.frontFraction);
if exist('spr', 'var'), S1.springLbIn = spr.springLbIn; S1.wheelRate_Npmm = spr.wheelRate_Npmm; S1.motionRatio = spr.motionRatio; end
if exist('bend', 'var'), S1.crank_mm = bend(iF(b)); else, S1.crank_mm = 0; end
fid = fopen(fullfile(od, 'MR002F_summary.json'), 'w'); fprintf(fid, '%s', jsonencode(S1, 'PrettyPrint', true)); fclose(fid);
save(fullfile(od, 'MR002F_package.mat'), 'car', 'cF', 'V', 'S', 'B', 'R', 'TB', 'TM', 'G', 'pF', 'pts', 'P', 'K');
fprintf('MR002F BUILD DONE %s\n', datestr(now));

function S = buildS(B, V)
S = frameStations(B, struct());
S.mh.y = V.MH_Y; S.post.y = V.POST_Y; S.fh.y = V.FH_Y;          % keep the MR002E widths the tabs were solved on
end
function V = readVars(f)
V = struct(); L = splitlines(fileread(f));
for i = 1:numel(L), tk = regexp(L{i}, '^"([A-Za-z0-9_]+)"\s*=\s*([-0-9.eE+]+)', 'tokens', 'once'); if ~isempty(tk), V.(tk{1}) = str2double(tk{2}); end, end
end
function writeVars(f, V)
fn = fieldnames(V); fid = fopen(f, 'w');
for k = 1:numel(fn), fprintf(fid, '"%s" = %.4f\r\n', fn{k}, V.(fn{k})); end
fclose(fid);
end
