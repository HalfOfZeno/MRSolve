function fam = aeroMapFamily(indexFile, opts)
%AEROMAPFAMILY Load an aero map family: the index CSV and every map file it names (16 Nov 2026, the aero chat's
% interface Handoffs/MR003_aero_MRSolve_map_interface_r0.md, sections 1-2 and P1.2).
%
%   fam = aeroMapFamily('aero_map_MR003_revA_index.csv')
%   fam = aeroMapFamily(indexFile, struct('folder', dir))
%
% Index file: one row per map. Columns are matched case-insensitively with underscores and spaces removed:
%   config (full | front | wings), hFW0_mm, FW hole, RW hole (L / M / H), file (or file_name / map), and the sidecar
%   scalars basis, cfdFactor_recommended, cfdFactor_sd, yawFactor_5deg, yawFactor_10deg, xFWlow_m, xUTlow_m, hUT0_mm,
%   rho_ref, V_ref, source.
% Map files: hF_mm, hR_mm, ClA, CdA, CoP (+ ClA_F, ClA_R, z_drag_m, the itemised columns of interface section 2.1).
% Each file goes through aeroMapFromTable. On top of what it returns, every map carries:
%   - the UNCLAMPED CoP grid (aeroMapFromTable clamps to 0.05-0.95; a front-wing-only map has a true front share
%     above 1, interface section 2.2 item 2);
%   - ClA_F, ClA_R, zDrag_m grids when the file has them (same grid as ClA);
%   - convention ('cop' by default: the CoP column already holds the parts' drag pitching moment, so z_drag must NOT
%     be applied on top; 'itemised' is the interface's P2.1 and needs the four_corner_loads change);
%   - config, hFW0_mm, fwHole, rwHole, file and the sidecar scalars.
% fam.index is the index table plus column k (position in fam.maps). Pick one map with aeroMapSelect.
% Teaching note: the family is a lookup over the design choices the aero chat left to MRSolve (front-wing height,
% flap holes); each map is still a function of the two ride heights only.
if nargin < 2 || isempty(opts), opts = struct(); end
folder = getfield_or(opts, 'folder', fileparts(indexFile));
I = readtable(indexFile, 'FileType', 'text', 'Delimiter', ',', 'TextType', 'char', 'VariableNamingRule', 'preserve');
nm = lower(regexprep(I.Properties.VariableNames, '[_\s]', ''));
col = @(c) colOf(I, nm, c);
cfg = col({'config', 'configuration'}); fil = col({'file', 'filename', 'map', 'mapfile'});
if isempty(cfg) || isempty(fil), error('aeroMapFamily:index', 'The index needs a config column and a file column.'); end
hfw = col({'hfw0mm', 'hfw0', 'fwclearancemm'}); fwh = col({'fwhole', 'holefw', 'fw'}); rwh = col({'rwhole', 'holerw', 'rw'});
n = height(I); fam = struct('index', I, 'maps', {cell(n, 1)});
side = {'basis', 'cfdfactorrecommended', 'cfdfactorsd', 'yawfactor5deg', 'yawfactor10deg', 'xfwlowm', 'xutlowm', 'hut0mm', 'rhoref', 'vref'};
sideOut = {'basis', 'cfdFactor_recommended', 'cfdFactor_sd', 'yawFactor_5deg', 'yawFactor_10deg', 'xFWlow_m', 'xUTlow_m', 'hUT0_mm', 'rho_ref', 'V_ref'};
srcCol = col({'source', 'provenance'});
for k = 1:n
    f = cellstr(fil(k)); f = f{1};
    if ~isfile(f), f = fullfile(folder, f); end
    src = sprintf('aero map family: %s', f);
    if ~isempty(srcCol), s = cellstr(srcCol(k)); if ~isempty(s{1}), src = s{1}; end, end
    if startsWith(lower(strtrim(src)), 'flat')
        error('aeroMapFamily:source', 'Row %d: a map source must not start with "flat" (aeroMap would treat it as the constants).', k);
    end
    T = readtable(f, 'FileType', 'text', 'VariableNamingRule', 'preserve');
    mp = aeroMapFromTable(T, struct('source', src));
    tn = lower(regexprep(T.Properties.VariableNames, '[_\s]', ''));
    mp.CoP = gridCol(T, tn, {'cop', 'copfront', 'copfrontfrac', 'frontshare'}, mp, mp.CoP);   % unclamped
    mp.ClA_F = gridCol(T, tn, {'claf'}, mp, []); mp.ClA_R = gridCol(T, tn, {'clar'}, mp, []);
    mp.zDrag_m = gridCol(T, tn, {'zdragm', 'zdrag'}, mp, []);
    mp.convention = lower(char(getfield_or(opts, 'convention', 'cop')));
    c = cellstr(cfg(k)); mp.config = lower(strtrim(c{1}));
    mp.hFW0_mm = numOf(hfw, k); mp.fwHole = strOf(fwh, k); mp.rwHole = strOf(rwh, k); mp.file = f;
    for j = 1:numel(side)
        v = col(side(j));
        if isempty(v), continue, end
        if iscell(v) || ischar(v) || isstring(v), s = cellstr(v(k)); mp.(sideOut{j}) = s{1}; else, mp.(sideOut{j}) = v(k); end
    end
    fam.maps{k} = mp;
end
fam.index.k = (1:n)';
end

function G = gridCol(T, tn, cands, mp, fallback)
% grid one column of the file onto the map's (hF_mm, hR_mm) grid, exactly as aeroMapFromTable grids ClA
G = fallback;
j = find(ismember(tn, cands), 1); if isempty(j), return, end
hF = colOf(T, tn, {'hfmm', 'hf', 'hfront', 'hfrontmm', 'frontrideheight', 'frontrideheightmm', 'rhf'});
hR = colOf(T, tn, {'hrmm', 'hr', 'hrear', 'hrearmm', 'rearrideheight', 'rearrideheightmm', 'rhr'});
v = double(T.(T.Properties.VariableNames{j})); ok = isfinite(hF) & isfinite(hR) & isfinite(v);
[HR, HF] = meshgrid(mp.hR_mm, mp.hF_mm);
if ~mp.gridded && all(ismember(HF(:), hF(ok))) && all(ismember(HR(:), hR(ok)))
    G = NaN(size(HF));
    for k = find(ok)'
        i = find(mp.hF_mm == hF(k)); jj = find(mp.hR_mm == hR(k));
        if ~isempty(i) && ~isempty(jj), G(i, jj) = v(k); end
    end
    if ~any(isnan(G(:))), return, end
end
FI = scatteredInterpolant(hF(ok), hR(ok), v(ok), 'natural', 'nearest'); G = FI(HF, HR);
end

function v = colOf(T, names, cands)
v = [];
for c = cands
    k = find(strcmp(names, c{1}), 1);
    if ~isempty(k)
        v = T.(T.Properties.VariableNames{k});
        if isnumeric(v), v = double(v(:)); end
        return
    end
end
end

function x = numOf(v, k)
x = NaN; if isempty(v), return, end
if isnumeric(v), x = v(k); else, s = cellstr(v(k)); x = str2double(s{1}); end
end

function s = strOf(v, k)
s = ''; if isempty(v), return, end
if isnumeric(v), s = num2str(v(k)); else, c = cellstr(v(k)); s = upper(strtrim(c{1})); end
end
