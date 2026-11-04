% dev_mr004_kerb_grid (4 Nov 2026): what the rare vertical case is, in the SimSuite's own 36-state transient - tyre-
% equivalent link-load factor at the struck corner vs kerb height and strike speed, and the speeds the endurance lap
% actually corners at (where kerbs are struck). Prints a table; writes reports/MR004/kerb_grid.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004');
car = carMR004(struct('frame', false)); car = carDerive(car); veh = build_vehicle(car);
st = getfield_or(car, 'structure', structureDefaults()); ggv = build_ggv(veh, st.speeds_mps);
L = load(fullfile(root, 'reports', 'MR003', 'stage1i_surface.mat'), 'ctx'); V = []; AY = [];
for k = 1:numel(L.ctx.tracks.endurance), r = lap_sim(L.ctx.tracks.endurance{k}, veh, ggv, 2); V = [V; r.V(:)]; AY = [AY; abs(r.lat_g(:))]; end %#ok<AGROW>
q = @(x, p) interp1(linspace(0, 1, numel(x)), sort(x), p);
cor = AY >= 0.7 * max(AY);
fprintf('endurance ensemble: V mean %.1f m/s, V95 %.1f | cornering (|ay| >= 70 %% of max) V median %.1f, V95 %.1f m/s\n', mean(V), q(V, 0.95), q(V(cor), 0.5), q(V(cor), 0.95));
Vs = unique(round([q(V(cor), 0.5), q(V(cor), 0.95), 60 / 3.6, q(V, 0.95)], 1)); Hs = [0.025 0.050 0.075];
G = nan(numel(Hs), numel(Vs), 2); lift = false(numel(Hs), numel(Vs));
for i = 1:numel(Hs)
    for j = 1:numel(Vs)
        KS = kerbStrikeLoads(car, struct('V_mps', Vs(j), 'height_m', Hs(i), 'length_m', 1.0));
        G(i, j, :) = KS.factor; lift(i, j) = any(KS.minTyreFz_N(1:2:3) <= 0);
        fprintf('h %3.0f mm, V %5.1f m/s (%3.0f km/h): factor F %.2f R %.2f | struck wheel lifts %d | min Fz %s\n', 1000 * Hs(i), Vs(j), 3.6 * Vs(j), KS.factor, lift(i, j), mat2str(round(KS.minTyreFz_N)));
    end
end
save(fullfile(out, 'kerb_grid.mat'), 'G', 'Vs', 'Hs', 'lift', 'V', 'AY');
fprintf('KERB GRID DONE %s\n', datestr(now));
