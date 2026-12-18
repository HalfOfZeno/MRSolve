function V = viewAeroPackage(out)
%VIEWAEROPACKAGE View payload of stage 'aeroPackage' (stageAeroPackage), schema 1 (18 Nov 2026, SHADOW; merge to
% solveline/views): what the Aero map page draws.
%
%   V = viewAeroPackage(out)
% V (m^2, mm, points)
%   .schema 1 .stage 'aeroPackage' .specId .specHash .files .static (hF_mm hR_mm) .sidecar
%   .maps     per map: label config hFW0_mm fwHole rwHole hF_mm hR_mm ClA CdA CoP ClA_F ClA_R (grids: rows hF, columns hR)
%             file and .s (the values at the static ride heights: ClA CdA CoP ClA_F ClA_R)
%   .nominal  index of full FW90 M/M
%   .scores   label uncapped capped barF barR (sorted, best uncapped first)
%   .side     frame (X Z lines), tyres, wings (envelope edges), rule lines, mounts - the side sketch
%   .facts    struct array: quantity value unit source
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'aeroPackage', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'files', out.files, 'static', out.static, 'sidecar', out.sidecar);
M = out.maps; st = out.static;
for k = 1:numel(M)
    M(k).label = regexprep(sprintf('%s FW%g %s/%s', M(k).config, M(k).hFW0_mm, M(k).fwHole, M(k).rwHole), '/$', '');
    s = struct();
    for f = {'ClA', 'CdA', 'CoP', 'ClA_F', 'ClA_R'}
        s.(f{1}) = interp2(M(k).hR_mm, M(k).hF_mm, M(k).(f{1}), st.hR_mm, st.hF_mm);
    end
    M(k).s = s;
end
V.maps = M;
V.nominal = find(strcmp({M.config}, 'full') & [M.hFW0_mm] == min([M.hFW0_mm]) & strcmp({M.fwHole}, 'M') & strcmp({M.rwHole}, 'M'), 1);
[~, o] = sort([out.scores.uncapped], 'descend'); V.scores = out.scores(o);

% side sketch
g = out.geom; p = out.params; R = p.TYRE_OD / 2; sg = out.frameSeg; n = size(sg, 1);
X = [sg(:, [1 4]), NaN(n, 1)]'; Z = [sg(:, [3 6]), NaN(n, 1)]';
V.side = struct('X', X(:)', 'Z', Z(:)', 'tyreR', R, 'tyreZ', p.TYRE_RL, 'wheelbase', p.WHEELBASE, ...
    'fw', struct('x', [g.fw_te_x - g.fw_chord, g.fw_te_x], 'chord', g.fw_chord, 'elements', g.fw_elements, 'span', g.fw_span), ...
    'rw', struct('x', [g.rw_le_x, g.rw_te_x], 'zLow', g.rw_low_z, 'chord', g.rw_chord, 'elements', g.rw_elements, 'designX', g.rw_design_line_x), ...
    'rule', struct('xFront', -R - out.rule.ahead_mm, 'xRear', p.WHEELBASE + R + out.rule.behind_mm, 'rearMaxZ', out.rule.rearMaxZ_mm, ...
        'frontMaxZ', out.rule.frontMaxZ_mm, 'source', out.rule.source), ...
    'mounts', out.mounts, 'fwSettings', unique([M.hFW0_mm]));

% facts with their source files
rows = {};
if ~isempty(V.nominal)
    m = M(V.nominal); src = ['runs/_dev/aero_revA/' m.file];
    lab = sprintf('%s at the static ride heights %g / %g mm', m.label, st.hF_mm, st.hR_mm);
    rows(end + 1, :) = {['ClA, ' lab], m.s.ClA, 'm^2', src};
    rows(end + 1, :) = {['CdA, ' lab], m.s.CdA, 'm^2', src};
    rows(end + 1, :) = {['CoP (front share), ' lab], m.s.CoP, '-', src};
    rows(end + 1, :) = {['front / rear split ClA_F, ' lab], m.s.ClA_F, 'm^2', src};
    rows(end + 1, :) = {['front / rear split ClA_R, ' lab], m.s.ClA_R, 'm^2', src};
end
sc = out.sidecar;
tk = regexp(sc.source, 'undertray NOT modelled \(constants ClA ([\d.]+)', 'tokens', 'once');
if ~isempty(tk), rows(end + 1, :) = {'PLACEHOLDER: undertray ClA (a constant inside the full maps; not modelled)', str2double(tk{1}), 'm^2', out.files.index}; end
rows(end + 1, :) = {sprintf('recommended CFD factor on ClA (sd %.2f)', sc.cfdFactorSd), sc.cfdFactor, '-', out.files.index};
rows(end + 1, :) = {'yaw factor at 5 deg', sc.yaw5, '-', out.files.index};
rows(end + 1, :) = {'yaw factor at 10 deg', sc.yaw10, '-', out.files.index};
tk = regexp(out.wingLoads, 'FW (\d+) N.*RW (\d+) N', 'tokens', 'once');
if ~isempty(tk)
    rows(end + 1, :) = {'front wing mount design force, skeleton META wing_loads', str2double(tk{1}), 'N', out.files.skeleton};
    rows(end + 1, :) = {'rear wing mount design force, skeleton META wing_loads', str2double(tk{2}), 'N', out.files.skeleton};
end
if ~isempty(V.scores)
    b = V.scores(1);
    rows(end + 1, :) = {sprintf('best scored configuration, uncapped points: %s', b.label), b.uncapped, 'pts', out.files.score};
    rows(end + 1, :) = {sprintf('same configuration, capped points (bars %g / %g N m/deg)', b.barF, b.barR), b.capped, 'pts', out.files.score};
end
gr = out.geomRows;
for k = 1:numel(gr), rows(end + 1, :) = {gr(k).note, gr(k).value, gr(k).unit, gr(k).source}; end %#ok<AGROW>
rows(end + 1, :) = {'FS 2027 T 8.2.3: foremost X allowed (700 mm ahead of the front tyres)', V.side.rule.xFront, 'mm', out.rule.source};
rows(end + 1, :) = {'FS 2027 T 8.2.3: rearmost X allowed (250 mm behind the rear tyres)', V.side.rule.xRear, 'mm', out.rule.source};
V.facts = cell2struct(rows, {'quantity', 'value', 'unit', 'source'}, 2);
end
