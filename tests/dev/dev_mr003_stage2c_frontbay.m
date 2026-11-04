% dev_mr003_stage2c_frontbay (4 Nov 2026, user: "bulkhead forward + raise rack", no wishbone re-solve):
%  1. layout: add the team pedal box (240 W x 330 D x 230 H, supplier drawings, +20 mm envelope) to B; frameStations moves
%     the bulkhead forward until the envelope is >= 25 + 3 (build) mm behind the bulkhead structure (FSAE F.8.6.3 / FS T
%     3.20.1). Every other station is the stage 1l value. Old layout kept as MR003_layout_v2.mat.
%  2. front corner: wishbones (upper / lower bj, mf, mr) HELD at the v2c solve; only the tie rod (rack raised above the pedal
%     box, frameCornerBoxes tie_inner Z) and the actuation (rocker under the upper FBHS, levers <= 100 mm, pedal-box / rack
%     keep-outs) are re-solved. Old solve kept as solve_front_generic_v2c.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
f = fullfile(out, 'MR003_layout.mat'); Ly = load(f);
if ~isfield(Ly.B, 'pedalBox'), copyfile(f, fullfile(out, 'MR003_layout_v2.mat')); end
Ly.B.pedalBox = struct('width', 240, 'depth', 330, 'height', 230, 'oversize', 20, 'clearance', 25 + 3);
S0 = Ly.S; S = frameStations(Ly.B, S0.v);
fn = setdiff(fieldnames(S0), fieldnames(S)); for k = 1:numel(fn), S.(fn{k}) = S0.(fn{k}); end
fprintf('bulkhead X %.1f -> %.1f (%.1f mm forward); pedal envelope X %.1f..%.1f, Y +-%.1f, Z %.1f..%.1f\n', S0.bh.x, S.bh.x, S0.bh.x - S.bh.x, S.pedalEnv(1, :), S.pedalEnv(2, 2), S.pedalEnv(3, :));
d = [S.fh.x - S0.fh.x, S.mh.x - S0.mh.x, S.post.x - S0.post.x, S.driver.toe - S0.driver.toe]; fprintf('other stations moved: %s (must be 0)\n', mat2str(d, 3));
Ly.S = S; save(f, '-struct', 'Ly');
car = carMR003(struct('geometry', false, 'layout', 'MR003_layout.mat'));
R = checkFrameRules(S); T = R.table; disp(T(~T.pass | contains(T.rule, 'F.8.6'), :));
disp(car.chassis.cornerBoxFront_mm.tie_inner); disp(car.chassis.actuationKeepOutFront);
rp = rankedParams(car, 'front'); prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
fs = fullfile(out, 'solve_front_generic.mat'); L = load(fs);
if ~isfile(fullfile(out, 'solve_front_generic_v2c.mat')), copyfile(fs, fullfile(out, 'solve_front_generic_v2c.mat')); end
c2 = car; c2.geometry.hpFront = L.hp;
hold = {'front:upper.bj', 'front:upper.mf', 'front:upper.mr', 'front:lower.bj', 'front:lower.mf', 'front:lower.mr'};
[hp, RR] = optimizeCornerRanked(c2, 'front', struct('seed', 'car', 'nStarts', 16, 'stages', 'both', 'rng', 11, 'progress', prog, 'fixed', {hold}));
c1 = hpToCorner(hp, rp, 'front'); [d1, g1] = evaluateCornerR(c1, rp); c0 = hpToCorner(L.hp, rp, 'front'); d0 = evaluateCornerR(c0, rp);
fprintf('front v3: feasible %d gMax %.3g\n', RR.feasible, RR.gMax); disp(RR.cornerStages); disp(RR.actuationStages);
fn = fieldnames(d1);
for k = 1:numel(fn), if isnumeric(d1.(fn{k})) && isscalar(d1.(fn{k})), fprintf('%-16s v2c %10.4f  v3 %10.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k})); end, end
P = @(c, a, b) c.(a).(b); for nm = {'upper', 'bj'; 'upper', 'mf'; 'upper', 'mr'; 'lower', 'bj'; 'lower', 'mf'; 'lower', 'mr'; 'tie', 'inner'; 'tie', 'outer'}'
    fprintf('%-6s %-5s v2c %s  v3 %s\n', nm{1}, nm{2}, mat2str(P(c0, nm{1}, nm{2}), 5), mat2str(P(RR.corner, nm{1}, nm{2}), 5)); end
cr = RR.corner; u = (cr.rocker.p2 - cr.rocker.p1) / norm(cr.rocker.p2 - cr.rocker.p1); lv = @(p) norm((p - cr.rocker.p1) - ((p - cr.rocker.p1) * u.') * u);
fprintf('rocker levers: pushrod %.1f damper %.1f mm; pivot %s damper eye %s\n', lv(cr.rocker.pushrod), lv(cr.rocker.damper), mat2str((cr.rocker.p1 + cr.rocker.p2) / 2, 5), mat2str(cr.damper.chassis, 5));
axle = 'front'; seed = 'generic'; ns = 16; d0 = L.d0;
save(fs, 'hp', 'RR', 'd0', 'd1', 'g1', 'axle', 'seed', 'ns');
fprintf('S2C DONE %s\n', datestr(now));
