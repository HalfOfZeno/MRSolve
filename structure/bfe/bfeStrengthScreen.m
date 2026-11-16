function SR = bfeStrengthScreen(F, S, car, opts)
%BFESTRENGTHSCREEN The frame strength screen for the MR003 CAD freeze (16 Nov 2026), on the rebuilt beam FE:
%   (1) STATIC: the suspension's own design cases (structure/frameLoadCasesFE: lap-sim peak lateral / braking /
%       traction / combined, 3 g bump, curb strike; every corner, mirrored; the chain pull) with inertia relief. Rare
%       design cases are held to the FS T 3.2.4 welded yield, 180 MPa; recurring lap-sim peaks ('ggv') to 180 / sf.
%   (2) FATIGUE: every fibre (2 ends x 8 points round the section) of every member gets its stress history over the
%       QSS endurance laps (structure/frameFatigueSpectrum: lap samples on a 15-load unit basis), rainflow-counted,
%       Miner damage on the EN 1993-1-9 Table 8.7 single-slope curve for welded CHS joints (FAT 45 at a chord / brace
%       wall ratio of 1, up to 2 x at t0/ti >= 2; m 5; gamma_Mf 1.15) over the design life (1100 km).
%   (3) LUGS: every chassis pickup as an M8 grade 8.8 bolt in DOUBLE shear through two steel tabs: bolt shear
%       (EN 1993-1-8 Table 3.4, shank in the shear planes), pin bearing of each tab (Table 3.10) and the minimum lug
%       geometry for the tab thickness (Table 3.9: end distance a and side distance c past the hole).
%   SR = bfeStrengthScreen(F, S, car)         F = bfeBuild(model), S = frameStations, car = the car (corners, masses)
%   SR = bfeStrengthScreen(F, S, car, opts)
%     opts.sfRecurring  1.5 (recurring peaks to 120 MPa; IIW / the 4 Nov review's practice)
%     opts.fatigue      true;  opts.fatigueOpts  passed to frameFatigueSpectrum (FAT, m, gammaMf, designLife_km, tracks)
%     opts.lug          struct: d 8 (mm), d0 8.2 (hole), t 3.0 (tab), fy 350 (MPa; 1020 / S355-class sheet),
%                       fub 800 (8.8), gammaM0 1.0, gammaM2 1.25
%     opts.mapOpts      passed to bfeAsFM (pickup -> node map)
%   SR.static   table member, cls, tube, util (worst case, recurring cases already x sf), case, kind
%   SR.fatigue  table member, D (Miner sum over the design life, worse end / fibre), life_km, dsC (detail used)
%   SR.lugs     table pickup, F_N (worst case), case, boltShear, bearing, a_req_mm, c_req_mm (util = demand / capacity)
%   SR.offNode  the pickups more than one OD + tab from their node (bfeAsFM); SR.summary  lines for the report
% Teaching note: three questions, three failure modes. Static asks "does it yield once?", fatigue "does a crack start
% at a weld toe after a season of laps?", the lug "does the bolt or the tab let go?". A frame member can pass the first
% and still fail the second: the weld toe sees the RANGE of stress every lap, not the peak once.
if nargin < 4 || isempty(opts), opts = struct(); end
FM = bfeAsFM(F, S, car, getfield_or(opts, 'mapOpts', struct()));
[LC, mN, info] = frameLoadCasesFE(car, FM);
nE = size(F.E, 1); rho = 7.85e-6;                               % kg / mm^3
mt = rho * F.A(:) .* F.L(:); m = mN(:);
for e = 1:nE, m(F.E(e, :)) = m(F.E(e, :)) + mt(e) / 2; end     % the tubes' own mass at their ends
toCases = @(L) arrayfun(@(c) struct('name', c.name, 'loads', [find(any(c.F ~= 0, 2)), c.F(any(c.F ~= 0, 2), :)]), L);
% ---------------------------------------------------------------- (1) static
sf = getfield_or(opts, 'sfRecurring', 1.5);
R = bfeSolveStatic(F, toCases(LC), struct('masses', m, 'allow', 180));
U = zeros(nE, numel(R)); lab = F.lab(:);
for k = 1:numel(R)
    [~, ia] = ismember(lab, R(k).members.member); u = R(k).members.util(ia);
    if strcmp(LC(k).kind, 'ggv'), u = u * sf; end
    U(:, k) = u;
end
[uMax, kMax] = max(U, [], 2);
SR.static = sortrows(table(lab, F.cls(:), F.tube(:), uMax, {LC(kMax).name}', {LC(kMax).kind}', ...
    'VariableNames', {'member', 'cls', 'tube', 'util', 'case', 'kind'}), 'util', 'descend');
SR.reactionMax_N = max([R.reactionMax]);
% ---------------------------------------------------------------- (2) fatigue
SR.fatigue = table();
if getfield_or(opts, 'fatigue', true)
    fat = frameFatigueSpectrum(car, FM, getfield_or(opts, 'fatigueOpts', struct()));
    RU = bfeSolveStatic(F, toCases(fat.LCunit), struct('masses', m));
    th = (0:7) * pi / 4; Z = F.I(:) ./ (F.D(:) / 2); nU = numel(RU);
    Uc = zeros(nE, nU, 16);
    for k = 1:nU
        ef = RU(k).elForce;
        for en = 1:2
            My = ef(:, 5 + 6 * (en - 1)); Mz = ef(:, 6 + 6 * (en - 1));
            for q = 1:8, Uc(:, k, 8 * (en - 1) + q) = ef(:, 7) ./ F.A(:) + (My * sin(th(q)) - Mz * cos(th(q))) ./ Z; end
        end
    end
    H = fat.C * reshape(permute(Uc, [2 1 3]), nU, []);          % samples x (element fastest, fibre)
    % detail category per element end (EN 1993-1-9 Table 8.7 via the wall ratio to the thickest OTHER member at the node)
    dsC = fat.FAT * ones(nE, 2);
    for e = 1:nE
        for en = 1:2
            oe = find(any(F.E == F.E(e, en), 2)); oe(oe == e) = [];
            if ~isempty(oe), dsC(e, en) = fat.FAT * (1 + min(max(max(F.t(oe)) / F.t(e) - 1, 0), 1)); end
        end
    end
    D = zeros(nE, 16); scale = fat.nLapsLife / fat.lapsInHistory;
    for col = 1:size(H, 2)
        e = mod(col - 1, nE) + 1; fib = ceil(col / nE); en = 1 + (fib > 8);
        c = rainflow(H(:, col));
        if isempty(c), continue, end
        D(e, fib) = scale * sum(c(:, 1) .* (c(:, 2) * fat.gammaMf / dsC(e, en)) .^ fat.m) / 2e6;
    end
    [Dmax, fw] = max(D, [], 2); enW = 1 + (fw > 8); dsW = dsC(sub2ind(size(dsC), (1:nE)', enW));
    SR.fatigue = sortrows(table(lab, F.cls(:), F.tube(:), Dmax, fat.designLife_km ./ max(Dmax, 1e-12), dsW, ...
        'VariableNames', {'member', 'cls', 'tube', 'D', 'life_km', 'dsC'}), 'D', 'descend');
    SR.fatigueMeta = rmfield(fat, {'C', 'LCunit'});
end
% ---------------------------------------------------------------- (3) lugs (M8 8.8 in double shear, two tabs)
lg = getfield_or(opts, 'lug', struct());
d = getfield_or(lg, 'd', 8); d0 = getfield_or(lg, 'd0', 8.2); t = getfield_or(lg, 't', 3.0);
fy = getfield_or(lg, 'fy', 350); fub = getfield_or(lg, 'fub', 800);
gM0 = getfield_or(lg, 'gammaM0', 1.0); gM2 = getfield_or(lg, 'gammaM2', 1.25);
Fv = 2 * 0.6 * fub * (pi * d ^ 2 / 4) / gM2;                    % two shear planes, shank
Fb = 1.5 * t * d * fy / gM0;                                    % per tab (pin bearing)
P = info.pickups; kinds = containers.Map({LC.name}, {LC.kind});
P.kind = cellfun(@(c) kinds(c), P.('case'), 'UniformOutput', false);
P.Fd = P.F_N .* (1 + (sf - 1) * strcmp(P.kind, 'ggv'));        % recurring peaks factored like the frame
[g, pk] = findgroups(P.pickup);
Fd = splitapply(@max, P.Fd, g); cs = splitapply(@(f, c) c(find(f == max(f), 1)), P.Fd, P.('case'), g);
a_req = Fd / 2 * gM0 / (2 * t * fy) + 2 * d0 / 3;               % per tab: F_tab = Fd / 2
c_req = Fd / 2 * gM0 / (2 * t * fy) + d0 / 3;
SR.lugs = sortrows(table(pk, Fd, cs, Fd / Fv, (Fd / 2) / Fb, a_req, c_req, ...
    'VariableNames', {'pickup', 'F_N', 'case', 'boltShear', 'bearing', 'a_req_mm', 'c_req_mm'}), 'F_N', 'descend');
SR.lugSpec = struct('d', d, 'd0', d0, 't', t, 'fy', fy, 'Fv_N', Fv, 'FbPerTab_N', Fb);
SR.offNode = getfield_or(FM, 'offNode', {});
% ---------------------------------------------------------------- summary
L = {};
L{end + 1} = sprintf('Static: worst %s %.2f (%s, %s); %d members > 1.0 (recurring peaks x %.1f, design cases at 180 MPa)', ...
    SR.static.member{1}, SR.static.util(1), SR.static.('case'){1}, SR.static.kind{1}, nnz(SR.static.util > 1), sf);
if ~isempty(SR.fatigue)
    L{end + 1} = sprintf('Fatigue (%g km, FAT %g, m %g, gMf %.2f): worst %s D = %.2f (life %.0f km); %d members D > 1', ...
        SR.fatigueMeta.designLife_km, SR.fatigueMeta.FAT, SR.fatigueMeta.m, SR.fatigueMeta.gammaMf, SR.fatigue.member{1}, ...
        SR.fatigue.D(1), SR.fatigue.life_km(1), nnz(SR.fatigue.D > 1));
end
L{end + 1} = sprintf('Lugs (M8 8.8 double shear, 2 x %.1f mm tabs): worst %s %.0f N: bolt %.2f, bearing %.2f; lug a >= %.1f, c >= %.1f mm', ...
    t, SR.lugs.pickup{1}, SR.lugs.F_N(1), SR.lugs.boltShear(1), SR.lugs.bearing(1), SR.lugs.a_req_mm(1), SR.lugs.c_req_mm(1));
if ~isempty(SR.offNode), L{end + 1} = sprintf('Off-node pickups (bending in the host tube): %s', strjoin(SR.offNode, ', ')); end
SR.summary = L;
end
