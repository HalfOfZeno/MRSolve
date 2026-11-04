% dev_mr005_stage1ref (4 Nov 2026): the REFERENCE candidate of the MR005 station pick - MR003 v3's own stations (pedal box
% applied after its search, stage 1m), re-derived under the FS 2027 rule layer, on the MR005 mass budget (unsprung model,
% real tyre), scored on the direct lap sim. The MR005 surface fits worse than MR003's (event-time GP hold-out R2 0.76-0.78
% vs 0.84-0.85: a 2x wider mass / K box), so a surrogate proposal must BEAT the known stations directly to be taken.
% Writes reports/MR005/stage1_Lref.mat in the dev_mr005_stage1 format.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR005');
fprintf('MR005 stage 1 reference start %s\n', datestr(now));
L3 = load(fullfile(o3, 'MR003_layout.mat')); Ls = load(fullfile(out, 'stage1i_surface.mat'), 'ctx', 'Vc'); J = load(fullfile(o3, 'stage1j.mat'), 'Tmin');
cB = applyUnsprungModel(L3.car); if isfield(cB, 'derived'), cB = rmfield(cB, 'derived'); end
cB.structure.compliance.model = 'rigid'; cB.powertrain.engine.redline_rpm = 14400; if isfield(cB.powertrain, 'control'), cB.powertrain = rmfield(cB.powertrain, 'control'); end
S3 = frameStations(L3.B, L3.R.v);                                       % MH width from FS T 4.1 (rules/cockpitTemplates)
fn3 = setdiff(fieldnames(L3.S), fieldnames(S3)); for k = 1:numel(fn3), S3.(fn3{k}) = L3.S.(fn3{k}); end
RRf = checkFrameRules(S3); fprintf('MR003 v3 stations under FS 2027: %d rows fail\n', RRf.nFailed); if RRf.nFailed, disp(RRf.table(RRf.g(:) > 1e-3, :)); end
t1 = tic; [P3, T3, A3, per3] = mr003FsDirect(cB, 'full', Ls.ctx, Ls.Vc, J.Tmin); cB.setup.arbFront_NmPerDeg = A3(1); cB.setup.arbRear_NmPerDeg = A3(2);
fprintf('DIRECT full aero ref: %.2f %s (times %s, bars %s, %.0f s)\n', mean(P3), mat2str(per3, 4), mat2str(T3, 5), mat2str(round(A3)), toc(t1));
RB = L3.R; RB.S = S3; RB.feasible = RRf.nFailed == 0; RB.lines = {'MR003 v3 stations (reference), re-derived under FS 2027'};
if ~isfield(RB, 'pred'), RB.pred = table(NaN, 'VariableNames', {'full'}); end
B = L3.B; L0 = S3.L; P3 = mean(P3);
save(fullfile(out, 'stage1_Lref.mat'), 'cB', 'RB', 'B', 'P3', 'T3', 'A3', 'per3', 'L0');
fprintf('STAGE1 REF DONE %s\n', datestr(now));
