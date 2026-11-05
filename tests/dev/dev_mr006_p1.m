% dev_mr006_p1 (5 Nov 2026, MR006 - team process: mass target -> minimum wheelbase -> wheelbase sweep -> track sweep ->
% suspension on axes -> stations on the axes -> frame / aero / torsion / fatigue). STEP 1-2 here, on DIRECT lap-sim
% evaluations (mr003SurrogateEvalTimes = the full QSS + MMM-calibrated lateral limit + best coarse bars per car, scored
% with FS 2027 D 9.1.1 against the FSG26 Tmin), not a fitted surface.
% Mass model (the latest fully built car, MR005 design A at ClA 5.45 with its sized frame: reports/MR005F/R2_A/package.mat):
% total mass and CG height from massProperties, K = its sized-frame 1216 N m/deg (the torsion assumption step 5 confirms),
% aero = the MR005-F FS-scored target (ClA 5.45, CoP = front fraction, mr003SurrogateEvalTimes' neutral-balance rule).
% env MR006_P1 = ff | lmin | wb | tr ; MR006_FF (front fraction for wb / tr), MR006_L (wheelbase m for tr), MR006_LMIN (mm).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); o5 = fullfile(root, 'reports', 'MR005');
o5f = fullfile(root, 'reports', 'MR005F'); out = fullfile(root, 'reports', 'MR006'); if ~isfolder(out), mkdir(out); end
mode = getenv('MR006_P1'); fprintf('MR006 P1 (%s) start %s\n', mode, datestr(now));
AT = load(fullfile(o5f, 'aero_target.mat'));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; arbFix = L.arbFix; aF = L.aF; aR = L.aR;
J = load(fullfile(o3, 'stage1j.mat'), 'pick', 'Tmin'); Tmin = J.Tmin;
base = mr005Base(); base.aero.CL = AT.target / base.aero.A; base.aero.CD = (AT.CdAb + AT.target / AT.LD) / base.aero.A;
PK = load(fullfile(o5f, 'R2_A', 'package.mat')); MP = massProperties(PK.carF);
m0 = MP.total_kg; h0 = MP.cgHeight_m; K0 = PK.R.Kcar_NmPerDeg; ff0 = MP.frontFraction;
fprintf('mass model: %.1f kg, CG %.0f mm, front %.1f %%, K %.0f N m/deg, ClA %.2f\n', m0, 1000 * h0, 100 * ff0, K0, AT.target);
ev = @(x) mr003SurrogateEvalTimes(x, base, ctx, aF, aR, Vc, []);
pts = @(y) fsScore2027(y(1:4), Tmin);
if ~strcmp(mode, 'lmin'), try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 4); end, catch ME, fprintf('no pool: %s\n', ME.message); end, end
switch mode
    case 'ff'
        % STEP 1a: the front weight fraction the lap sim wants (the TARGET the stations must deliver; step 4 = the RESULT)
        g = 0.38:0.02:0.52; X = [g', repmat([h0 m0 1.550 K0 1.250 1.210], numel(g), 1)];
        T = sweep(X, ev, pts, {'frontFrac'}, 1); save(fullfile(out, 'p1_ff.mat'), 'T', 'X');
    case 'lmin'
        % STEP 1b: the shortest wheelbase the packaging allows - every FS 2027 frame / cockpit row (driver at 29 deg with the
        % T 4 templates + tolerances, 915 mm hip-to-pedal, vertical Front Hoop, 8 deg Main Hoop lean, engine / diff / chain
        % clearances, FS T 2.9.1 >= 1525) as the hard constraint, the wheelbase as the objective
        B = mr005FrameBase(); Ls = load(fullfile(o5f, 'stage1_surface.mat'));
        sur = struct('lo', Ls.RS.lo, 'hi', Ls.RS.hi, 'names', {Ls.RS.names}, 'predict', @(x) -1000 * x(:, 4));
        sur.lo(1) = 0.30; sur.hi(1) = 0.60;   % the front fraction is not limited here (step 4 targets it)
        [cB, RB] = optimizeFrameLayout(base, sur, struct('base', B, 'configs', {{'full'}}, 'fixedVars', struct('lean', 8, 'dFH', 0), ...
            'nStarts', 6, 'maxEvals', 3000, 'wIzz', 0, 'rules', struct('fast', true)));
        fprintf('  %s\n', RB.lines{:});
        MPm = massProperties(cB); fprintf('LMIN %.1f mm (feasible %d), front %.1f %% at that layout\n', RB.S.L, RB.feasible, 100 * MPm.frontFraction);
        S = RB.S; save(fullfile(out, 'p1_lmin.mat'), 'cB', 'RB', 'S', 'B');
    case 'wb'
        % STEP 1c: wheelbase sweep from the packaging minimum, at the target front fraction
        ff = str2double(getenv('MR006_FF')); Lmin = str2double(getenv('MR006_LMIN')) / 1000;
        g = Lmin + (0:0.025:0.200); X = [repmat([ff h0 m0], numel(g), 1), g', repmat([K0 1.250 1.210], numel(g), 1)];
        T = sweep(X, ev, pts, {'wheelbase_m'}, 4); save(fullfile(out, 'p1_wb.mat'), 'T', 'X');
    case 'tr'
        % STEP 2: tracks (front x rear) at the chosen wheelbase; FS T 2.9.2 smaller >= 75 % of larger; overall width is held
        % by the FS T 2.9 / D cone-course practice in the box (1.10..1.40 m, the MR005-F surface box)
        ff = str2double(getenv('MR006_FF')); Lw = str2double(getenv('MR006_L'));
        [tf, tr] = ndgrid(1.15:0.05:1.35, 1.15:0.05:1.35); ok = min(tf, tr) >= 0.75 * max(tf, tr); tf = tf(ok); tr = tr(ok);
        X = [repmat([ff h0 m0 Lw K0], numel(tf), 1), tf(:), tr(:)];
        T = sweep(X, ev, pts, {'trackFront_m', 'trackRear_m'}, [6 7]); save(fullfile(out, 'p1_tr.mat'), 'T', 'X');
end
fprintf('MR006 P1 %s DONE %s\n', mode, datestr(now));

function T = sweep(X, ev, pts, nm, col)
n = size(X, 1); Y = nan(n, 7); P = nan(n, 1); t0 = tic;
parfor i = 1:n, Y(i, :) = ev(X(i, :)); end
for i = 1:n, if all(isfinite(Y(i, 1:4))), P(i) = pts(Y(i, :)); end, end
T = array2table([X(:, col), P, Y(:, 1:5)], 'VariableNames', [nm, {'FSpts', 'accel_s', 'skid_s', 'autoX_s', 'endur_s', 'ayMMM_g'}]);
disp(T); [pb, ib] = max(P);
fprintf('BEST %s = %s: %.2f FS pts (%.0f s for %d cars)\n', strjoin(nm, '/'), mat2str(X(ib, col), 4), pb, toc(t0), n);
end
