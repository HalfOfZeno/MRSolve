% dev_mr003_tabfix (3 Nov 2026): the FBHS front-leg pickups (FLFAI, FUFAI) came out at 7.63 mm tab because the box used the
% bulkhead half-width (190) and the rail is 190.37 at that X. Move both points +Y onto the corrected 8 mm band, then re-verify:
% corner constraints (all g <= 0), lexicographic metrics vs the solved ones, and full-car points.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
car = carMR003(); rp = rankedParams(car, 'front'); hp = car.geometry.hpFront;
c0 = hpToCorner(hp, rp, 'front'); [d0, g0] = evaluateCornerR(c0, rp);
bF = car.chassis.cornerBoxFront_mm; c1 = c0;
c1.lower.mf(2) = max(c1.lower.mf(2), bF.lower_mf(1, 2)); c1.upper.mf(2) = max(c1.upper.mf(2), bF.upper_mf(1, 2));
[d1, g1] = evaluateCornerR(c1, rp);
fprintf('lower.mf Y %.3f -> %.3f, upper.mf Y %.3f -> %.3f; gMax %.4f -> %.4f\n', c0.lower.mf(2), c1.lower.mf(2), c0.upper.mf(2), c1.upper.mf(2), max(g0), max(g1));
fn = fieldnames(d0); for k = 1:numel(fn), if isnumeric(d0.(fn{k})) && isscalar(d0.(fn{k})), fprintf('%-16s %10.4f %10.4f %+9.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k}), d1.(fn{k}) - d0.(fn{k})); end, end
hp1 = cornerToHp(c1, hp);
G = load(fullfile(out, 'MR003_geometry.mat')); hpFront = hp1; hpRear = G.hpRear; label = [G.label ' + FBHS tab fix (+Y 0.37 mm)'];
Ls = load(fullfile(out, 'stage1c_surface.mat')); ctx = Ls.ctx; cfg = Ls.cfg;
p0 = arrayfun(@(q) eventPoints('points', aeroConfig(car, cfg{q}), ctx), 1:3);
car1 = car; car1.geometry.hpFront = hp1; if isfield(car1, 'derived'), car1 = rmfield(car1, 'derived'); end
p1 = arrayfun(@(q) eventPoints('points', aeroConfig(car1, cfg{q}), ctx), 1:3);
fprintf('points %s -> %s\n', mat2str(p0, 6), mat2str(p1, 6));
if max(g1) <= 1e-9, save(fullfile(out, 'MR003_geometry.mat'), 'hpFront', 'hpRear', 'label'); fprintf('TABFIX SAVED\n'); else, fprintf('TABFIX NOT SAVED (constraint)\n'); end
