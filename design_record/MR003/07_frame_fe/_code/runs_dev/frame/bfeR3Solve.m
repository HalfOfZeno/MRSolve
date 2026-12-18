function R = bfeR3Solve(M, S, opts)
%BFER3SOLVE Build and check one r3 frame variant (17 Nov 2026, frame workstream, SHADOW in runs/_dev/frame).
%   R = bfeR3Solve(M, S)          M = bfeModelR3(...), S = frameStations of the pick
%   R = bfeR3Solve(M, S, opts)    opts.clear (true): clearances; opts.cloud / opts.ie (cached engine cloud / capsules)
% Steps: bfeBuild -> shear-plate sections -> free-free torsion (bfeSolveTorsion) -> mass (tubes + real plate mass) ->
% T 1.1.11 views (bfeTriangulation) -> pickup-node test (r2 decision 11) -> clearances to the posed engine cloud and the
% intake / exhaust capsules (rev C, MRSolve tolerances: intake 15 + 3.2, exhaust 15 + 4.0; engine 15 + 2).
% Shear plate (r2 #9): racking stiffness of a t-mm steel web in the bay CL-CU-PM-PB as one equivalent diagonal,
% A_eq = knock * t * G * L^3 / (E * a * b)   (a = bay length, b = mean bay height, L = diagonal length): equal racking
% stiffness k = G t a / b of the panel and E A_eq a^2 / L^3 of the diagonal. Bending / torsion of the diagonal ~ 0, and it
% is non-structural for T 1.1.11 (plates don't count, r2 #9).
if nargin < 3 || isempty(opts), opts = struct(); end
F = bfeBuild(M);
Em = 200e3; Gm = Em / 2.6; rho = 7.85e-6;
ip = find(strcmp(F.tube, 'PLT')); plateMass = 0; R.plateAeq = [];
for e = ip(:)'
    nm = strsplit(F.lab{e}, '-'); bayN = M.plates.bay; if endsWith(nm{1}, '_'), bayN = strcat(bayN, '_'); end
    Q = zeros(4, 3); for k = 1:4, Q(k, :) = F.X(F.id.(bayN{k}), :); end
    a = max(Q(:, 1)) - min(Q(:, 1)); area = polyarea(Q(:, 1), Q(:, 3)); b = area / a;
    Aeq = M.plates.knock * M.plates.t * Gm * F.L(e)^3 / (Em * a * b);
    F.A(e) = max(Aeq, 1e-6); F.I(e) = 1; F.J(e) = 2; F.structural(e) = false;
    plateMass = plateMass + area * M.plates.t * rho; R.plateAeq(end+1) = Aeq;
end
T = bfeSolveTorsion(F);
R.K = T.K; R.massTube = T.mass - sum(rho * F.A(ip) .* F.L(ip)); R.massPlate = plateMass; R.mass = R.massTube + plateMass;
R.zeroModes = T.zeroModes; R.warn = F.warn; R.split = T.split; R.members = T.members; R.nMembers = size(F.E, 1);
R.massByTube = T.massByTube; R.topology = M.topology; R.info = M.info;
% ---- T 1.1.11 views ----------------------------------------------------------------------------------------------------
vn = fieldnames(M.views); R.views = struct(); R.viewFree = struct();
for k = 1:numel(vn), V = bfeTriangulation(F, vn{k}); R.views.(vn{k}) = V.mechanisms; R.viewFree.(vn{k}) = strjoin(V.free, ' '); end
% ---- pickup-node test (r2 #11): (i) side view: a member besides the straight run; (ii) plan: one member >= 30 deg out
hn = fieldnames(M.hosts); pk = cell(numel(hn), 6);
for k = 1:numel(hn)
    h = M.hosts.(hn{k}); n = F.id.(h); r = find(any(F.E == n, 2)); d = zeros(numel(r), 3);
    for j = 1:numel(r), o = F.E(r(j), F.E(r(j), :) ~= n); d(j, :) = F.X(o, :) - F.X(n, :); end
    sx = d(:, [1 3]); ok = vecnorm(sx, 2, 2) > 5; sx = sx(ok, :) ./ vecnorm(sx(ok, :), 2, 2);
    side = false;                                            % two side-view directions that are not one straight line
    for i = 1:size(sx, 1), for j = i + 1:size(sx, 1)
        c = abs(sx(i, 1) * sx(j, 2) - sx(i, 2) * sx(j, 1));     % |sin| of the angle between them
        if c > sind(10), side = true; end
    end, end
    pl = d(:, 1:2); okp = vecnorm(pl, 2, 2) > 20; pa = atan2d(abs(pl(okp, 2)), abs(pl(okp, 1)));
    if isempty(pa), pa = 0; end
    pk(k, :) = {hn{k}, h, numel(r), side, max(pa), side && max(pa) >= 30};
end
R.pickupTest = cell2table(pk, 'VariableNames', {'pickup', 'node', 'nMembers', 'sideTriangulated', 'planAngleMax', 'pass'});
% ---- clearances ----------------------------------------------------------------------------------------------------------
if gf(opts, 'clear', true)
    cloud = gf(opts, 'cloud', []); if isempty(cloud), cloud = partGeometry(S, 'engine'); end
    ie = gf(opts, 'ie', []); if isempty(ie), ie = ieEnvelopesRevB(S, struct('file', fullfile(suiteRoot(), 'data', 'car', 'MR003', 'MR003_ie_capsules_revC.csv'))); end
    m = size(F.E, 1); cEng = inf(m, 1); cIE = inf(m, 1); wIE = repmat({''}, m, 1);
    for e = 1:m
        a = F.X(F.E(e, 1), :); b = F.X(F.E(e, 2), :); rt = F.D(e) / 2;
        if strcmp(F.tube{e}, 'PLT'), continue, end
        cEng(e) = min(segPts(a, b, cloud)) - rt;
        for k = 1:numel(ie)
            tol = 3.2; if strcmpi(ie(k).kind, 'exhaust'), tol = 4.0; end
            mg = min(segPts(a, b, ie(k).P)) - ie(k).r - rt - ie(k).clr - tol;
            if mg < cIE(e), cIE(e) = mg; wIE{e} = ie(k).name; end
        end
    end
    ko = gf(opts, 'rearKO', []); cR = inf(m, 1); wR = repmat({''}, m, 1);
    for e = 1:m
        if strcmp(F.tube{e}, 'PLT') || isempty(ko), continue, end
        a = F.X(F.E(e, 1), :); b = F.X(F.E(e, 2), :); rt = F.D(e) / 2;
        for k = 1:numel(ko)
            mg = min(segPts(a, b, ko(k).P)) - ko(k).r - rt - 17;
            if mg < cR(e), cR(e) = mg; wR{e} = ko(k).name; end
        end
    end
    R.clear = table(F.lab, F.cls, F.tube, round(cEng, 1), round(cEng - 17, 1), round(cIE, 1), wIE, round(cR, 1), wR, ...
        'VariableNames', {'member', 'cls', 'tube', 'engine_mm', 'engineMargin_mm', 'ieMargin_mm', 'ieCapsule', 'rearMargin_mm', 'rearObject'});
    R.rearMinMargin = min(cR);
    R.clear = sortrows(R.clear, 'engineMargin_mm');
    R.engineMinMargin = min(cEng - 17); R.ieMinMargin = min(cIE);
    fi = find(contains({ie.name}, 'filter F1'), 1);
    if ~isempty(fi)
        R.filterName = ie(fi).name; fm = inf(m, 1);
        for e = 1:m
            if strcmp(F.tube{e}, 'PLT'), continue, end
            fm(e) = min(segPts(F.X(F.E(e, 1), :), F.X(F.E(e, 2), :), ie(fi).P)) - ie(fi).r - F.D(e) / 2 - ie(fi).clr - 3.2;
        end
        [R.filterMargin, ef] = min(fm); R.filterMember = F.lab{ef};
    end
end
R.F = F;
end

function d = segPts(a, b, P)
u = b - a; L2 = u * u'; t = max(0, min(1, ((P - a) * u') / L2)); d = vecnorm(P - (a + t .* u), 2, 2);
end
function v = gf(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end
