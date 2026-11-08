% dev_mr003_stage1d (2 Nov 2026): sensitivity of the MR003 stage-1 optimum to the three stations that landed on a
% limit or moved furthest (reported to the user before the stations are frozen). Same surface, rules, FE as stage 1c.
%   lean9  : Main Hoop lean held at 9.0 deg (optimum sat at the F.5.8.3 10 deg limit)
%   fh0    : Front Hoop held where the MR003_REF sketch puts it relative to the cockpit (dFH = 0)
%   cock0  : cockpit (hip X) held at the MR003_REF position (dxD = 0) - the rack / tie-rod geometry the surface cannot price
% Each variant: layout optimum, direct lap-sim points (none/front/full), rules; saved as MR003_layout_<tag>.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
Ls = load(fullfile(out, 'stage1c_surface.mat')); RS = Ls.RS; ctx = Ls.ctx; cfg = Ls.cfg;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
vars = {'lean9', struct('L', 1550, 'lean', 9.0); 'fh0', struct('L', 1550, 'dFH', 0); 'cock0', struct('L', 1550, 'dxD', 0)};
for k = 1:size(vars, 1)
    t0 = tic;
    [c, R] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', vars{k, 2}, 'nStarts', 6));
    p = arrayfun(@(q) eventPoints('points', aeroConfig(c, cfg{q}), ctx), 1:3);
    fprintf('\n== %s (%.0f s) ==\n', vars{k, 1}, toc(t0)); fprintf('  %s\n', R.lines{:}); fprintf('  direct points %s  mean %.2f\n', mat2str(p, 5), mean(p));
    bad = R.rules(~R.rules.pass, 1:2); if ~isempty(bad), disp(bad); end
    car = c; S = R.S; save(fullfile(out, sprintf('MR003_layout_%s.mat', vars{k, 1})), 'car', 'S', 'B', 'R', 'p');
end
fprintf('STAGE1D DONE %s\n', datestr(now));
