function map = aeroMapSelect(fam, config, hFW0_mm, fwHole, rwHole)
%AEROMAPSELECT One map from an aero map family (aeroMapFamily) for a configuration, a front-wing static clearance and a
% pair of flap holes (16 Nov 2026, interface Handoffs/MR003_aero_MRSolve_map_interface_r0.md section 1, P1.2).
%
%   map = aeroMapSelect(fam, 'full')                   the family's nominal clearance and holes
%   map = aeroMapSelect(fam, 'full', 75)               75 mm front-wing clearance, nominal holes
%   map = aeroMapSelect(fam, 'full', 80, 'H', 'M')     FW hole H, RW hole M
%
% An exact row is returned as it is. Otherwise:
%   - between two front-wing clearances of the nominal-hole family the maps are blended linearly (they share one
%     ride-height grid); outside the family's range the nearest end is used and map.source says so;
%   - holes other than the nominal pair are added as deltas measured at the nominal clearance h0:
%         map(h, holes) = map(h, nominal) + [ map(h0, holes) - map(h0, nominal) ]
%     (superposition: the hole changes the wing's load, the clearance changes the ground effect; rev A has no
%     cross-terms to do better).
% The CoP is blended through the FRONT LOAD (ClA * CoP), not as a ratio, so the blend of two maps is the map of the
% blended loads. Nominal = the hole pair present at the most clearances; h0 = the clearance with the most hole pairs.
if nargin < 3, hFW0_mm = []; end
if nargin < 4, fwHole = ''; end
if nargin < 5, rwHole = ''; end
cfgs = cellfun(@(m) m.config, fam.maps, 'UniformOutput', false);
in = find(strcmpi(cfgs, config));
if isempty(in), error('aeroMapSelect:config', 'No "%s" maps in the family (have: %s).', config, strjoin(unique(cfgs), ', ')); end
M = fam.maps(in);
h = cellfun(@(m) m.hFW0_mm, M); fw = cellfun(@(m) m.fwHole, M, 'UniformOutput', false); rw = cellfun(@(m) m.rwHole, M, 'UniformOutput', false);
pair = strcat(fw, '|', rw);
[up, ~, ip] = unique(pair); cntH = accumarray(ip, 1); [~, iNom] = max(cntH); nomPair = up{iNom};
[uh, ~, ih] = unique(h); cntP = accumarray(ih, 1); [~, iH0] = max(cntP); h0 = uh(iH0);
if isempty(hFW0_mm) || ~isfinite(hFW0_mm), hFW0_mm = h0; end
if isempty(fwHole) || isempty(rwHole)
    np = strsplit(nomPair, '|');
    if isempty(fwHole), fwHole = np{1}; end
    if isempty(rwHole), rwHole = np{2}; end
end
want = [upper(fwHole) '|' upper(rwHole)];
k = find(h == hFW0_mm & strcmp(pair, want), 1);
if ~isempty(k), map = M{k}; return, end
% 1) the nominal-hole family at the requested clearance
nom = find(strcmp(pair, nomPair)); [hs, o] = sort(h(nom)); nom = nom(o);
note = '';
if hFW0_mm <= hs(1), base = M{nom(1)}; if hFW0_mm < hs(1), note = sprintf(' (clearance %.0f below the family, %.0f used)', hFW0_mm, hs(1)); end
elseif hFW0_mm >= hs(end), base = M{nom(end)}; if hFW0_mm > hs(end), note = sprintf(' (clearance %.0f above the family, %.0f used)', hFW0_mm, hs(end)); end
else
    j = find(hs <= hFW0_mm, 1, 'last'); w = (hFW0_mm - hs(j)) / (hs(j + 1) - hs(j));
    base = blend(M{nom(j)}, M{nom(j + 1)}, 1 - w, w);
end
map = base; map.hFW0_mm = hFW0_mm;
src = sprintf('%s FW%.0f %s', config, hFW0_mm, strrep(nomPair, '|', '/'));
% 2) the hole delta at h0
if ~strcmp(want, nomPair)
    kh = find(h == h0 & strcmp(pair, want), 1); kn = find(h == h0 & strcmp(pair, nomPair), 1);
    if isempty(kh) || isempty(kn), error('aeroMapSelect:hole', 'No %s map at the nominal clearance %.0f mm to take the hole delta from.', want, h0); end
    map = blend(map, M{kh}, 1, 1, M{kn});
    map.fwHole = upper(fwHole); map.rwHole = upper(rwHole);
    src = sprintf('%s FW%.0f %s (hole delta at %.0f)', config, hFW0_mm, strrep(want, '|', '/'), h0);
end
map.source = sprintf('aeroMapSelect: %s from %s%s', src, base.source, note);
end

function m = blend(a, b, wa, wb, c)
% m = wa*a + wb*b (- c, when given: m = a + b - c with wa = wb = 1), field by field, the CoP through the front load
if ~isequal(a.hF_mm, b.hF_mm) || ~isequal(a.hR_mm, b.hR_mm), error('aeroMapSelect:grid', 'Maps to blend must share one ride-height grid.'); end
m = a; sub = nargin > 4;
FA = a.ClA .* a.CoP; FB = b.ClA .* b.CoP;
m.ClA = wa * a.ClA + wb * b.ClA; m.CdA = wa * a.CdA + wb * b.CdA; FF = wa * FA + wb * FB;
if sub, m.ClA = m.ClA - c.ClA; m.CdA = m.CdA - c.CdA; FF = FF - c.ClA .* c.CoP; end
m.CoP = FF ./ max(abs(m.ClA), 1e-9) .* sign(m.ClA + (m.ClA == 0));
for f = {'ClA_F', 'ClA_R', 'zDrag_m'}
    if isfield(a, f{1}) && ~isempty(a.(f{1})) && isfield(b, f{1}) && ~isempty(b.(f{1}))
        if strcmp(f{1}, 'zDrag_m')     % the drag line height blends through the drag moment CdA * z
            Ma = a.CdA .* a.zDrag_m; Mb = b.CdA .* b.zDrag_m; MM = wa * Ma + wb * Mb;
            if sub, MM = MM - c.CdA .* c.zDrag_m; end
            m.zDrag_m = MM ./ max(m.CdA, 1e-9);
        else
            v = wa * a.(f{1}) + wb * b.(f{1}); if sub, v = v - c.(f{1}); end
            m.(f{1}) = v;
        end
    end
end
end
