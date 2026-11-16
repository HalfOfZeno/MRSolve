function E = ieEnvelopes(S, opts)
%IEENVELOPES Intake / exhaust intent keep-outs (MR003 rev A, 16 Nov 2026) in the car frame, posed with the engine.
% Source: data/car/MR003/MR003_intake_exhaust_envelopes_revA.csv = the project file MR003/MR003_intake_exhaust_envelopes_revA.csv
% from the intake / exhaust intent chat (the intent: MR003/MR003_intake_exhaust_envelopes_revA.md). Its engine anchors
% (intake flange, exhaust ports) are PLACEHOLDERS (+-50 mm) until rev B measures them on the engine STEP. Replaces the
% stopgap capsules of chassis/engineEnvelopes.m (kept for reproducing the 16 Nov runs: checkFrameRules opts.ieEnvelopes).
% Frames (Y LEFT in both, as MRSolve; chain / sprocket = car LEFT, exhaust = car RIGHT):
%   'engine'  origin on the countershaft axis in the engine mid-plane = car (1527, 0, 360) at the MR002E / MR002F
%             skeleton pose, pitch 0. Posed exactly like the engine CAD (frameStations / partGeometry): X shift
%             S.engineShift, pitch about the countershaft S.enginePose.th_deg (nose-up positive), then S.enginePose.dz.
%   'car_ra'  origin at the rear-axle centreline on the ground (X + S.L): the frame-hung tailpipe, muffler and outlet.
%
%   E = ieEnvelopes(S)       E = ieEnvelopes(S, opts)
%   opts.variant  filter 'B' (default: elbow after the throttle, filter rearward - rev A found variant A breaking the
%                 surface envelope at |Y| ~ 450 on MR002F) | 'A' (straight outboard LEFT, with its CV 1.7.3 access line)
%   opts.route    'R1' (default: tailpipe under the right half shaft, transverse muffler behind the rear frame) | 'R2'
%   opts.step     surface sampling step, mm (default 10)
%   opts.file     the CSV (default data/car/MR003/MR003_intake_exhaust_envelopes_revA.csv)
%   E(k): .name .kind ('intake' | 'exhaust') .frame .corners (8 x 3, car frame) .P (n x 3 surface points incl. corners)
%         .box (3 x 2 AABB) .clrStruct .clrFuel .clrCable .clrHeatShielded .clrHeatBare .governing (mm) .hard (logical)
%         .surface (logical: must lie inside the FS T 1.1.18 surface envelope, CV 1.3.1) .mass_kg .cg (1 x 3, car)
%         .status .note
if nargin < 2 || isempty(opts), opts = struct(); end
f = getfield_or(opts, 'file', fullfile(suiteRoot(), 'data', 'car', 'MR003', 'MR003_intake_exhaust_envelopes_revA.csv'));
T = readCsv(f);
variant = upper(getfield_or(opts, 'variant', 'B')); route = upper(getfield_or(opts, 'route', 'R1'));
step = getfield_or(opts, 'step', 10);
nm = T.name;
use = startsWith(nm, 'INT_') | ismember(nm, {'EXH_FLANGES', 'EXH_PRIM_BENDS', 'EXH_MERGE_42', 'EXH_SEC_21', 'EXH_SLIPJOINT'});
if strcmp(variant, 'A'), use = use & ~strcmp(nm, 'INT_FILTER_B');
else, use = use & ~ismember(nm, {'INT_FILTER_A', 'INT_ACCESS_CV173'}); end
if strcmp(route, 'R2'), use = use | strcmp(nm, 'EXH_MUFFLER_R2');
else, use = use | ismember(nm, {'EXH_TAIL_RUN', 'EXH_MUFFLER_T', 'EXH_OUTLET'}); end
% the pose (frameStations): countershaft after the X shift, pitch about it, then the height change
if isfield(S, 'enginePose'), pv = S.enginePose.pivot_xz; th = S.enginePose.th_deg; dz = S.enginePose.dz;
else, pv = [1527 + getfield_or(S, 'engineShift', 0), 360]; th = 0; dz = 0; end
toCar = @(p, frame) poseCar(p, frame, pv, th, dz, S.L);
E = struct('name', {}, 'kind', {}, 'frame', {}, 'corners', {}, 'P', {}, 'box', {}, 'clrStruct', {}, 'clrFuel', {}, ...
    'clrCable', {}, 'clrHeatShielded', {}, 'clrHeatBare', {}, 'governing', {}, 'hard', {}, 'surface', {}, 'mass_kg', {}, ...
    'cg', {}, 'status', {}, 'note', {});
for k = find(use(:))'
    lo = [T.xmin(k) T.ymin(k) T.zmin(k)]; hi = [T.xmax(k) T.ymax(k) T.zmax(k)];
    [cx, cy, cz] = ndgrid([lo(1) hi(1)], [lo(2) hi(2)], [lo(3) hi(3)]);
    C = [cx(:) cy(:) cz(:)];
    P = boxSurface(lo, hi, step);
    fr = T.frame{k};
    Cc = toCar(C, fr); Pc = toCar([P; C], fr);
    kind = 'exhaust'; if startsWith(nm{k}, 'INT_'), kind = 'intake'; end
    E(end + 1) = struct('name', nm{k}, 'kind', kind, 'frame', fr, 'corners', Cc, 'P', Pc, ...
        'box', [min(Cc); max(Cc)]', 'clrStruct', nz(T.clear_struct_mm(k)), 'clrFuel', nz(T.clear_fuel_mm(k)), ...
        'clrCable', nz(T.clear_cable_mm(k)), 'clrHeatShielded', nz(T.clear_heat_shielded_mm(k)), ...
        'clrHeatBare', nz(T.clear_heat_bare_mm(k)), 'governing', nz(T.governing_mm(k)), ...
        'hard', strcmpi(T.clearance_kind{k}, 'hard'), 'surface', strcmpi(T.surface_envelope{k}, 'inside'), ...
        'mass_kg', nz(T.mass_kg(k)), 'cg', toCar([T.cg_x(k) T.cg_y(k) T.cg_z(k)], fr), 'status', T.status{k}, 'note', T.note{k}); %#ok<AGROW>
end
end

function Q = poseCar(p, frame, pv, th, dz, L)
switch frame
    case 'engine'
        x = p(:, 1); z = p(:, 3); c = cosd(th); s = sind(th);
        Q = [pv(1) + x * c + z * s, p(:, 2), pv(2) - x * s + z * c + dz];
    case 'car_ra'
        Q = [L + p(:, 1), p(:, 2), p(:, 3)];
    otherwise
        error('ieEnvelopes:frame', 'Unknown frame ''%s''.', frame);
end
end

function P = boxSurface(lo, hi, step)
% points on the six faces of an axis-aligned box, spacing <= step
g = arrayfun(@(a, b) linspace(a, b, max(2, ceil((b - a) / step) + 1)), lo, hi, 'UniformOutput', false);
P = zeros(0, 3);
for ax = 1:3
    o = setdiff(1:3, ax); [u, v] = ndgrid(g{o(1)}, g{o(2)});
    for face = [lo(ax) hi(ax)]
        Q = zeros(numel(u), 3); Q(:, ax) = face; Q(:, o(1)) = u(:); Q(:, o(2)) = v(:); P = [P; Q]; %#ok<AGROW>
    end
end
end

function v = nz(x)
v = x; if ~isfinite(v), v = 0; end
end

function T = readCsv(f)
% parsed once per file version (the search calls this thousands of times)
persistent cache
d = dir(f); if isempty(d), error('ieEnvelopes:file', 'Envelope file %s not found.', f); end
key = sprintf('%s|%s', f, d.date);
if isempty(cache) || ~strcmp(cache.key, key)
    o = detectImportOptions(f, 'Delimiter', ',', 'TextType', 'char', 'VariableNamingRule', 'preserve');
    num = {'xmin', 'xmax', 'ymin', 'ymax', 'zmin', 'zmax', 'clear_fuel_mm', 'clear_cable_mm', 'clear_heat_shielded_mm', ...
        'clear_heat_bare_mm', 'clear_struct_mm', 'governing_mm', 'mass_kg', 'cg_x', 'cg_y', 'cg_z'};
    o = setvartype(o, num, 'double');
    o = setvartype(o, setdiff(o.VariableNames, num), 'char');
    cache = struct('key', key, 'T', readtable(f, o));
end
T = cache.T;
end
