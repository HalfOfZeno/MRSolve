% dev_mr003_leanscan (2 Nov 2026): Main Hoop lean held at MR003_LEAN (env), all else free, current rules / clearances.
% Tie-break rule (SimSuite threshold, MR003_Handoff 6.6: < 0.03 % of a lap is a tie): among tied layouts take the
% one with the most rule margin. Writes reports/MR003/MR003_layout_lean<deg>.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
ln = str2double(getenv('MR003_LEAN'));
Ls = load(fullfile(out, 'stage1c_surface.mat')); RS = Ls.RS; ctx = Ls.ctx; cfg = Ls.cfg;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
[c, R] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', struct('L', 1550, 'lean', ln), 'nStarts', 8));
p = arrayfun(@(q) eventPoints('points', aeroConfig(c, cfg{q}), ctx), 1:3);
fprintf('\n== lean %.1f ==\n', ln); fprintf('  %s\n', R.lines{:}); fprintf('  direct points %s mean %.3f\n', mat2str(p, 6), mean(p));
bad = R.rules(~R.rules.pass, 1:2); if ~isempty(bad), disp(bad); end
car = c; S = R.S; save(fullfile(out, sprintf('MR003_layout_lean%.0f.mat', 10 * ln)), 'car', 'S', 'B', 'R', 'p');
fprintf('LEANSCAN DONE %s\n', datestr(now));
