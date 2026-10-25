function map = aeroMapFromTable(src, opts)
%AEROMAPFROMTABLE Build car.aero.map from CFD / wind-tunnel data (25 Oct 2026, gap 6).
%
%   map = aeroMapFromTable(file)        .csv / .xlsx with one row per run
%   map = aeroMapFromTable(T)           a table with the same columns
%   map = aeroMapFromTable(..., opts)
%
% Columns (names are matched case-insensitively, units in the name are
% optional): hF_mm | hFront, hR_mm | hRear, then EITHER ClA, CdA [, CoP]
% (areas in m^2, CoP = front share 0..1) OR CL, CD [, CoP] with opts.A (m^2),
% OR the forces at one speed: Fz_N | downforce_N, Fx_N | drag_N, with
% opts.V_mps and opts.rho (default 1.225), plus optional FzFront_N /
% FzRear_N (then CoP = FzFront / (FzFront + FzRear)). Rows may be any set
% of (hF, hR) pairs: a full rectangular grid is used as is; a partial set is
% gridded with a natural-neighbour fit (scatteredInterpolant) on the
% convex hull of the runs and clamped outside it, and the map records the
% hull so the report can say where it extrapolates.
%
%   opts.A, opts.V_mps, opts.rho      as above
%   opts.hF_mm, opts.hR_mm            output grids (default: the unique run
%                                     values, or 2.5 mm steps over the hull)
%   opts.source                       text kept in map.source
%   opts.sign                         +1 (default) if the file's lift is
%                                     positive DOWN; -1 if positive UP
%
% The result has the fields aeroMap.m reads (enabled, hF_mm, hR_mm, ClA,
% CdA, CoP, source) plus .runs (the raw table) and .hull (the convex hull of
% the tested ride heights, mm). Switch it on with
%   car.aero.map = aeroMapFromTable('cfd_ridemap.csv', struct('source', 'CFD run 12'));
% and check it with aeroPlatformReport(car).
if nargin < 2 || isempty(opts), opts = struct(); end
if istable(src), T = src; srcName = 'table';
else
    srcName = src;
    [~, ~, ext] = fileparts(src);
    if any(strcmpi(ext, {'.xlsx', '.xls'})), T = readtable(src); else, T = readtable(src, 'FileType', 'text'); end
end
names = lower(strrep(T.Properties.VariableNames, '_', ''));
col = @(cands) findCol(T, names, cands);
hF = col({'hfmm', 'hf', 'hfront', 'hfrontmm', 'frontrideheight', 'frontrideheightmm', 'rhf'});
hR = col({'hrmm', 'hr', 'hrear', 'hrearmm', 'rearrideheight', 'rearrideheightmm', 'rhr'});
if isempty(hF) || isempty(hR), error('aeroMapFromTable:heights', 'Need front and rear ride-height columns (hF_mm, hR_mm).'); end
sgn = getfield_or(opts, 'sign', 1);
ClA = col({'cla', 'clam2', 'liftarea', 'scl'}); CdA = col({'cda', 'cdam2', 'dragarea', 'scd'}); CoP = col({'cop', 'copfront', 'copfrontfrac', 'frontshare', 'aerobalance', 'balance'});
if isempty(ClA)
    CL = col({'cl'}); CD = col({'cd'});
    if ~isempty(CL)
        A = getfield_or(opts, 'A', []); if isempty(A), error('aeroMapFromTable:area', 'CL / CD columns need opts.A (m^2).'); end
        ClA = CL * A; CdA = CD * A;
    else
        Fz = col({'fzn', 'fz', 'downforcen', 'downforce', 'lift', 'liftn'}); Fx = col({'fxn', 'fx', 'dragn', 'drag'});
        if isempty(Fz) || isempty(Fx), error('aeroMapFromTable:columns', 'Need ClA/CdA, CL/CD (+opts.A) or Fz/Fx (+opts.V_mps) columns.'); end
        V = getfield_or(opts, 'V_mps', []); if isempty(V), error('aeroMapFromTable:speed', 'Force columns need opts.V_mps.'); end
        q = 0.5 * getfield_or(opts, 'rho', 1.225) * V^2;
        ClA = Fz / q; CdA = Fx / q;
        if isempty(CoP)
            FzF = col({'fzfrontn', 'fzfront', 'frontdownforce', 'frontdownforcen'}); FzR = col({'fzrearn', 'fzrear', 'reardownforce', 'reardownforcen'});
            if ~isempty(FzF) && ~isempty(FzR), CoP = FzF ./ max(FzF + FzR, eps); end
        end
    end
end
ClA = sgn * ClA;
if isempty(CoP), CoP = 0.45 * ones(size(ClA)); warning('aeroMapFromTable:cop', 'No CoP column: 0.45 front assumed at every ride height.'); end
ok = isfinite(hF) & isfinite(hR) & isfinite(ClA) & isfinite(CdA) & isfinite(CoP);
hF = hF(ok); hR = hR(ok); ClA = ClA(ok); CdA = CdA(ok); CoP = CoP(ok);
if numel(hF) < 3, error('aeroMapFromTable:rows', 'Need at least 3 valid runs.'); end
% output grids
uF = unique(hF); uR = unique(hR);
full = numel(uF) * numel(uR) == numel(hF) && all(ismember([hF hR], combvec2(uF, uR), 'rows'));
gF = getfield_or(opts, 'hF_mm', []); gR = getfield_or(opts, 'hR_mm', []);
if isempty(gF), if full, gF = uF(:)'; else, gF = min(hF):2.5:max(hF); end, end
if isempty(gR), if full, gR = uR(:)'; else, gR = min(hR):2.5:max(hR); end, end
if numel(gF) < 2, gF = [gF(1) - 1, gF(1) + 1]; end
if numel(gR) < 2, gR = [gR(1) - 1, gR(1) + 1]; end
[HR, HF] = meshgrid(gR, gF);
if full
    mClA = zeros(numel(uF), numel(uR)); mCdA = mClA; mCoP = mClA;
    for k = 1:numel(hF), i = find(uF == hF(k)); j = find(uR == hR(k)); mClA(i, j) = ClA(k); mCdA(i, j) = CdA(k); mCoP(i, j) = CoP(k); end
    [UR, UF] = meshgrid(uR, uF);
    if isequal(gF(:)', uF(:)') && isequal(gR(:)', uR(:)')
        ClAg = mClA; CdAg = mCdA; CoPg = mCoP;
    else
        ClAg = interp2(UR, UF, mClA, HR, HF, 'linear'); CdAg = interp2(UR, UF, mCdA, HR, HF, 'linear'); CoPg = interp2(UR, UF, mCoP, HR, HF, 'linear');
    end
    hull = [min(hF) min(hR); max(hF) min(hR); max(hF) max(hR); min(hF) max(hR)];
else
    if numel(uF) < 2 || numel(uR) < 2, error('aeroMapFromTable:grid', 'Runs must span at least two front and two rear ride heights.'); end
    FI = scatteredInterpolant(hF, hR, ClA, 'natural', 'nearest'); ClAg = FI(HF, HR);
    FI.Values = CdA; CdAg = FI(HF, HR);
    FI.Values = CoP; CoPg = FI(HF, HR);
    try, k = convhull(hF, hR); hull = [hF(k) hR(k)]; catch, hull = [hF hR]; end
end
% fill any NaN from interp2 outside the data by nearest
ClAg = fillNearest(ClAg, HF, HR); CdAg = fillNearest(CdAg, HF, HR); CoPg = fillNearest(CoPg, HF, HR);
map = struct('enabled', true, 'hF_mm', gF(:)', 'hR_mm', gR(:)', 'ClA', ClAg, 'CdA', CdAg, 'CoP', min(max(CoPg, 0.05), 0.95), ...
    'source', getfield_or(opts, 'source', sprintf('aeroMapFromTable: %s (%d runs)', srcName, numel(hF))), ...
    'runs', table(hF, hR, ClA, CdA, CoP, 'VariableNames', {'hF_mm', 'hR_mm', 'ClA', 'CdA', 'CoP'}), 'hull', hull, 'gridded', ~full);
end

function X = fillNearest(X, HF, HR)
m = isnan(X);
if any(m(:)) && nnz(~m) >= 3
    FI = scatteredInterpolant(HF(~m), HR(~m), X(~m), 'linear', 'nearest'); X = FI(HF, HR);
end
end

function v = findCol(T, names, cands)
v = [];
for c = cands
    k = find(strcmp(names, c{1}), 1);
    if ~isempty(k), v = double(T.(T.Properties.VariableNames{k})); v = v(:); return; end
end
end

function P = combvec2(a, b)
[B, A] = meshgrid(b, a); P = [A(:) B(:)];
end
