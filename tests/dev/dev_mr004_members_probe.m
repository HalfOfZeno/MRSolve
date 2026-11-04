% dev_mr004_members_probe (4 Nov 2026): first run of the frame-member optimiser on the MR003 frame (v2c variables,
% MR003 car), both tube families, to check the load cases, the FE and the optimiser before the MR004 pipeline uses it.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); if ~isfolder(out), mkdir(out); end
car = carMR003();
FM = frameMacroModel(fullfile(root, 'reports', 'MR003', 'MR003_variables.txt'));
fprintf('frame model: %d nodes, %d elements, %d members; snapped ends: %d\n', size(FM.X, 1), size(FM.E, 1), height(FM.members), height(FM.snaps));
tic; [LC, mN, info] = frameLoadCasesFE(car, FM); fprintf('load cases (%d) in %.0f s, chain pull %.0f N\n', numel(LC), toc, info.chain_N);
disp({LC.name}');
G = groupsummary(info.pickups, 'pickup', 'max', 'F_N'); disp(G);
for k = 1:numel(LC), fprintf('%-50.50s sum F %s N\n', LC(k).name, mat2str(round(sum(LC(k).F(:, 1:3))))); end
fprintf('lumped sprung mass %.1f kg\n', sum(mN));
secB = repmat([25.4 1.24], height(FM.members), 1); iA = strcmp(FM.members.ruleClass, 'A'); iB = strcmp(FM.members.ruleClass, 'B');
secB(iA, :) = repmat([25 2.5], nnz(iA), 1); secB(iB, :) = repmat([25.4 1.6], nnz(iB), 1);
RB = frameFE(FM, secB, LC, struct('nodeMass', mN)); fprintf('baseline FE: K %.0f N m/deg, tubes %.2f kg, support residuals %s N\n', RB.K_NmPerDeg, RB.mass_kg, mat2str(round(RB.residual')));
Zb = RB.I ./ (RB.D / 2); sb = abs(RB.tension) ./ RB.A + RB.bending ./ Zb; ms = accumarray(FM.elMember, max(sb, [], 2), [], @max);
[ss, o] = sort(ms, 'descend'); for q = 1:15, fprintf('  baseline %-26s %6.0f MPa (axial part %5.0f)\n', FM.members.name{o(q)}, ss(q), max(accumarray(FM.elMember, max(abs(RB.tension) ./ RB.A, [], 2), [], @max) .* (1:height(FM.members) == o(q))')); end
fam = getenv('MR004_FAMILY'); if isempty(fam), fam = 'auto'; end
tic; R = optimizeFrameMembers(FM, car, struct('LC', LC, 'nodeMass', mN, 'debug', true, 'family', fam)); fprintf('optimiser %.0f s\n', toc);
fprintf('family %s: frame %.2f kg (baseline %.2f), K_FE %.0f (baseline %.0f), car K %.0f, points %+.2f\n', R.family, R.mass_kg, R.baseline.mass_kg, ...
    R.K_NmPerDeg, R.baseline.K_NmPerDeg, R.Kcar_NmPerDeg, R.pointsDelta);
disp(R.skus);
fn = fieldnames(R.alternatives); for k = 1:numel(fn), a = R.alternatives.(fn{k}); fprintf('  %s: %.2f kg, K %.0f, pts %.3f, skus %s\n', fn{k}, a.mass_kg, a.K, a.points, strjoin(a.skus, ', ')); end
disp(sortrows(R.members(:, {'member', 'role', 'ruleClass', 'sku', 'mass_kg', 'stressRatio', 'bucklingRatio', 'governingCase', 'energyShare', 'removed'}), 'stressRatio', 'descend'));
B = R.baseline.members; disp(sortrows(B(:, {'member', 'sku', 'stressRatio', 'bucklingRatio', 'governingCase'}), 'stressRatio', 'descend'));
disp(R.notes'); disp(R.snaps);
if ~isempty(R.braces), disp(R.braces(:, {'pair', 'loadPoint', 'host', 'toMember', 'length_mm', 'score'})); end
disp(R.mountFlags); fprintf('stuck: %s\n', strjoin(R.stuck', ', '));
fprintf('candidates generated: %d pairs\n', height(R.braceCandidates));
save(fullfile(out, ['members_probe_' fam '.mat']), 'R', 'LC', 'mN', 'info', 'FM');
fprintf('MEMBERS PROBE DONE %s\n', datestr(now));
