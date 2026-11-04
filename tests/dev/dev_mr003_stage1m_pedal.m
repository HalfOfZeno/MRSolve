% dev_mr003_stage1m_pedal (4 Nov 2026): re-apply the team pedal box to the stage 1l layout (frameStations: bulkhead
% forward, L-shaped pedal / MC keep-outs). Every other station = stage 1l. Old layout: MR003_layout_v2.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
f = fullfile(out, 'MR003_layout.mat'); if ~isfile(fullfile(out, 'MR003_layout_v2.mat')), copyfile(f, fullfile(out, 'MR003_layout_v2.mat')); end
Ly = load(fullfile(out, 'MR003_layout_v2.mat'));
Ly.B.pedalBox = struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20, 'clearance', 25 + 3);
S0 = Ly.S; S = frameStations(Ly.B, S0.v);
fn = setdiff(fieldnames(S0), fieldnames(S)); for k = 1:numel(fn), S.(fn{k}) = S0.(fn{k}); end
fprintf('bulkhead X %.1f -> %.1f; pedal zone %s; MC zone %s\n', S0.bh.x, S.bh.x, mat2str(S.pedalEnvPedal, 4), mat2str(S.pedalEnvMC, 4));
Ly.S = S; save(f, '-struct', 'Ly');
car = carMR003(struct('geometry', false, 'layout', 'MR003_layout.mat'));
disp(car.chassis.cornerBoxFront_mm.tie_inner);
fprintf('STAGE1M DONE %s\n', datestr(now));
