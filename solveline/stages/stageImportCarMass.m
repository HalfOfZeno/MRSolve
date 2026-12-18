function out = stageImportCarMass(spec, in, rc)
%STAGEIMPORTCARMASS Import stage named 'layoutMass' (20 Nov 2026, 'import2' solveline of importStages): the MASS RECORD of
% the final MR003A car for the Mass & layout page, in the shape of a stageLayoutMass output plus the car's mass table.
% No MR003A layoutMass run exists (the only layout runs are MR002G, layout L04B), so this stage takes the car as it was
% SCORED and the frame as it was ISSUED, and puts beside them every other mass the sources state. It never sizes,
% solves or scores; mass properties come from the suite's own mass/massProperties.m on the stored component tables.
%
%   def = stageImportCarMass()               stage definition
%   out = stageImportCarMass(spec, in, rc)   run it
% READS (stage options; defaults = the 20 Nov 2026 MR003A sources)
%   .frameFile     runs/_dev/frame2/r6p3b_final.mat, struct r63b: .tubeKg .hot (gusset ends, 0.080 kg each pair) .R.K
%                  .Rn.K .I.S (the frame's layout stations) .car (the car the frame load cases were built from)
%   .carFile       runs/_dev/dash2/lap/MR003A_r6p2_score.mat, c2 = the car of score job c050; its 'Chassis frame' row is
%                  set to the r6.3b frame (tubeKg + 0.080 x hot) and its stiffness to r63b.R.K, the same two lines that
%                  made the scored car RB_r6p3b in runs/_dev/dash2/lap/job_lap_traces.m (aero maps do not change mass)
%   .verifyFile    runs/_dev/cadpack/actuation/verify.mat: resR.outputsPath -> the rear corner run output, .out.cv = the
%                  rear half shaft over the wheel travel ('' = skip)
%   .partsFile     corners CAD parts list CSV (group, name, part, volume_mm3, mass_kg, mass_basis) ('' = skip)
%   .notesFile     a markdown note whose lines that state a car mass are carried word for word (default: the uprights
%                  basis note, which derives 320.8 kg from the static tyre loads of the frame load cases) ('' = skip)
% OUTPUT: the stageLayoutMass fields the view reads (.mode 'import' .stations .S .keyX .rules / .rulesAsDrawn (empty: no
%   rule check of these stations in the sources) .mass .frame .frameFE .unsprung .halfShaft .optimize [] .needs) plus
%   .car / .loadCaseCar (mass table, totals, CG, front fraction, corner weights) .massCheck .cadParts .gaps .files
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the frame record and the scored car');
F = load(in.files.frame, 'r63b'); r = F.r63b;
C = load(in.files.car, 'c2'); car = C.c2;
mc = car.mass.components; k = find(strncmp({mc.name}, 'Chassis frame', 13), 1);
frameKg = r.tubeKg + 0.08 * r.hot; mc(k).mass_kg = frameKg; car.mass.components = mc; car.chassis.torsionalStiffness_NmPerDeg = r.R.K;
gaps = {};
A = carRecord(car, 'scored car MR003A (RB_r6p3b): score job c050 car with the r6.3b frame row', gaps); gaps = A.gaps; A = rmfield(A, 'gaps');
B = []; if isfield(r, 'car') && isstruct(r.car) && isfield(r.car, 'mass'), B = carRecord(r.car, 'frame load-case car (r63b.car)', {}); gaps = [gaps, B.gaps]; B = rmfield(B, 'gaps'); end
% ---- stations of the r6.3b frame record
S = r.I.S; kx = struct();
nm = {'bulkhead', 'bh'; 'frontHoop', 'fh'; 'mainHoopBase', 'mh'; 'rearPost', 'post'; 'diff', 'diff'};
for j = 1:size(nm, 1)
    v = NaN; if isfield(S, nm{j, 2}) && isstruct(S.(nm{j, 2})) && isfield(S.(nm{j, 2}), 'x'), v = S.(nm{j, 2}).x; end
    kx.(nm{j, 1}) = v; if isnan(v), gaps{end + 1} = sprintf('station %s: not in r63b.I.S', nm{j, 1}); end %#ok<AGROW>
end
kx.rearAxle = NaN; if isfield(S, 'L'), kx.rearAxle = S.L; else, gaps{end + 1} = 'station rearAxle: not in r63b.I.S'; end
% ---- rear half shaft (rear corner run output, when the cache still has it)
hs = struct('travel_mm', [], 'articulation_deg', [], 'plunge_mm', [], 'planAngle_deg', NaN, 'elevationStatic_deg', NaN, ...
    'maxArticulation_deg', NaN, 'plungeRange_mm', [NaN NaN], 'cvLimits', struct('articulationMax_deg', NaN, 'articulationReport_deg', NaN, 'plungeMax_mm', NaN), 'source', '');
if ~isempty(in.files.verify)
    V = load(in.files.verify, 'resR'); f = fullfile(rc.codeRoot, V.resR.outputsPath);
    if isfile(f)
        Lc = load(f, 'out');
        if isfield(Lc.out, 'cv')
            cv = Lc.out.cv; hs.travel_mm = cv.travel_mm(:); hs.articulation_deg = cv.inboard_deg(:); hs.plunge_mm = cv.plunge_mm(:);
            hs.maxArticulation_deg = max(cv.inboard_deg); hs.plungeRange_mm = [min(cv.plunge_mm) max(cv.plunge_mm)];
            if isfield(cv, 'limits'), L = cv.limits; for q = {'articulationMax_deg', 'articulationReport_deg', 'plungeMax_mm'}, if isfield(L, q{1}), hs.cvLimits.(q{1}) = L.(q{1}); end, end, end
            hs.source = sprintf('%s (out.cv, rear corner run %s)', strrep(V.resR.outputsPath, '\', '/'), V.resR.runId);
        end
    end
end
if isempty(hs.travel_mm), gaps{end + 1} = 'rear half shaft over the wheel travel: the corner run output is not in the stage cache'; end
for q = {'planAngle_deg', 'elevationStatic_deg', 'articulationReport_deg', 'plungeMax_mm'}
    if (isfield(hs, q{1}) && isnan(hs.(q{1}))) || (isfield(hs.cvLimits, q{1}) && isnan(hs.cvLimits.(q{1}))), gaps{end + 1} = sprintf('half shaft %s: not in the corner run output', q{1}); end %#ok<AGROW>
end
gaps{end + 1} = 'frame-rule / packaging check of the r6.3b stations (FS 2027 T 3 / T 4 rows): not in the sources for MR003A (the Mass page rows are empty)';
% ---- CAD parts list (corners), by group
cad = struct('group', {}, 'nParts', {}, 'mass_kg', {}, 'basis', {});
if ~isempty(in.files.parts)
    T = readtable(in.files.parts, 'TextType', 'char', 'Delimiter', ',');
    [u, ~, j] = unique(T.group, 'stable');
    for q = 1:numel(u)
        s = j == q; b = unique(T.mass_basis(s)); cad(q) = struct('group', u{q}, 'nParts', nnz(s), 'mass_kg', sum(T.mass_kg(s), 'omitnan'), 'basis', strjoin(b(:)', ' / '));
    end
end
% ---- mass check: every total mass the sources state
chk = struct('quantity', {}, 'value_kg', {}, 'source', {});
chk(end + 1) = struct('quantity', A.label, 'value_kg', A.total_kg, 'source', 'massProperties(c2 with the r6.3b frame row)');
if ~isempty(B), chk(end + 1) = struct('quantity', B.label, 'value_kg', B.total_kg, 'source', 'massProperties(r63b.car)'); end
notes = {};
if ~isempty(in.files.notes)
    t = cellstr(readlines(in.files.notes, 'Encoding', 'UTF-8')); hit = t(contains(t, 'Total mass') | contains(t, 'Sprung mass') | contains(t, 'Unsprung mass per corner'));
    for q = 1:numel(hit)
        notes{end + 1} = strtrim(hit{q}); %#ok<AGROW>
        v = regexp(hit{q}, 'Total mass[^|]*\|\s*([\d.]+)\s*kg', 'tokens', 'once');
        if ~isempty(v), chk(end + 1) = struct('quantity', 'total mass in the load cases (sum of static tyre loads / g), word for word from the note', 'value_kg', str2double(v{1}), 'source', relName(in.files.notes, rc.codeRoot)); end %#ok<AGROW>
    end
end
vv = [chk.value_kg]; spread = max(vv) - min(vv);
mismatch = numel(vv) > 1 && spread > 0.5;
if mismatch, gaps{end + 1} = sprintf('MASS MISMATCH: the sources give %s kg (spread %.1f kg); this page uses the SCORED car, %.2f kg', strjoin(arrayfun(@(x) sprintf('%.2f', x), vv, 'UniformOutput', false), ' / '), spread, A.total_kg); end
% ---- the layoutMass shape
emptyRules = table(cell(0, 1), cell(0, 1), zeros(0, 1), cell(0, 1), cell(0, 1), false(0, 1), cell(0, 1), zeros(0, 1), ...
    'VariableNames', {'rule', 'check', 'value', 'limit', 'sense', 'pass', 'kind', 'margin'});
ms = struct('config', A.label, 'total_kg', A.total_kg, 'frontFraction', A.frontFraction, 'cgHeight_m', A.cgHeight_m, 'Izz_kgm2', A.Izz_kgm2);
if ~isempty(B), ms(2) = struct('config', B.label, 'total_kg', B.total_kg, 'frontFraction', B.frontFraction, 'cgHeight_m', B.cgHeight_m, 'Izz_kgm2', B.Izz_kgm2); end
u = A.unsprung_kg;
out = struct('specId', spec.id, 'specHash', spec.hash, 'mode', 'import (MR003A car record)', ...
    'stations', struct('v', [], 'source', sprintf('%s: r63b.I.S (the stations the r6.3b frame was built on)', relName(in.files.frame, rc.codeRoot))), ...
    'S', S, 'keyX', kx, 'rules', emptyRules, 'rulesAsDrawn', emptyRules, 'mass', {ms}, ...
    'frame', struct('mass_kg', frameKg, 'K_NmPerDeg', r.R.K), 'frameFE', struct('K_NmPerDeg', r.R.K, 'mass_kg', r.tubeKg), ...
    'unsprung', struct('total_kg', sum(u, 'omitnan'), 'front_kg', sum(u(1:2), 'omitnan'), 'rear_kg', sum(u(3:4), 'omitnan')), ...
    'halfShaft', hs, 'optimize', [], 'needs', {{}}, 'car', A, 'loadCaseCar', {B}, 'massCheck', {chk}, 'massNotes', {notes}, ...
    'mismatch', mismatch, 'cadParts', {cad}, 'gaps', {gaps}, ...
    'files', struct('frame', relName(in.files.frame, rc.codeRoot), 'car', relName(in.files.car, rc.codeRoot), 'verify', relName(in.files.verify, rc.codeRoot), ...
        'parts', relName(in.files.parts, rc.codeRoot), 'notes', relName(in.files.notes, rc.codeRoot)), ...
    'frameRow', struct('tube_kg', r.tubeKg, 'gusset_kg', 0.08 * r.hot, 'hotEnds', r.hot, 'total_kg', frameKg, 'K_NmPerDeg', r.R.K, 'Kout_NmPerDeg', r.Rn.K));
rc.progress(1, 'done');
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct('name', 'layoutMass', 'deps', {{'fn:massProperties'}}, 'needs', {{}}, 'options', {{'frameFile', 'carFile', 'verifyFile', 'partsFile', 'notesFile'}}, ...
    'inputs', @inputs, 'gate', @gate, 'summary', @summary);
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
d = fullfile(rc.codeRoot, 'runs', '_dev'); V = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view';
f = struct('frame', opt(sopts, 'frameFile', fullfile(d, 'frame2', 'r6p3b_final.mat')), 'car', opt(sopts, 'carFile', fullfile(d, 'dash2', 'lap', 'MR003A_r6p2_score.mat')), ...
    'verify', opt(sopts, 'verifyFile', fullfile(d, 'cadpack', 'actuation', 'verify.mat')), ...
    'parts', opt(sopts, 'partsFile', fullfile(V, 'MR003_demo_records', 'MR003_corners_parts_list.csv')), ...
    'notes', opt(sopts, 'notesFile', fullfile(V, 'MR003_uprights_r0', 'MR003_uprights_hubs_basis_r0.md')));
need = struct2cell(f)'; need = need(~cellfun(@isempty, need));
for k = 1:numel(need), if ~isfile(need{k}), error('MRSolve:importCarMass:file', 'Input file not found: %s', need{k}); end, end
in = struct('files', f); key = struct('files', slHashFiles(need, rc.codeRoot));
end

function g = gate(out)
A = out.car; w = out.gaps(startsWith(out.gaps, 'MASS MISMATCH'));
g = struct('pass', true, 'message', sprintf('IMPORT of the MR003A car record: %.2f kg with driver (%.2f kg car), front %.1f %%, CG height %.0f mm; frame row %.2f kg (tubes %.2f + gussets %.2f), K %.1f N m/deg; %d gaps', ...
    A.total_kg, A.car_kg, 100 * A.frontFraction, A.cg_mm(3), out.frameRow.total_kg, out.frameRow.tube_kg, out.frameRow.gusset_kg, out.frameRow.K_NmPerDeg, numel(out.gaps)), ...
    'metrics', struct(), 'warnings', {reshape(w, 1, [])});
end

function s = summary(out)
s = struct('imported', true, 'total_kg', out.car.total_kg, 'frontFraction', out.car.frontFraction, 'frame_kg', out.frameRow.total_kg, 'mismatch', out.mismatch);
end

% ------------------------------------------------------------------------------------------------- helpers
function R = carRecord(car, label, gaps)
P = massProperties(car); C = car.mass.components; iD = find(strcmpi({C.name}, 'Driver'), 1); if ~isempty(iD), C(iD).mass_kg = car.mass.driver_kg; end
T = struct('name', {C.name}, 'mass_kg', {C.mass_kg}, 'x_mm', {C.x_mm}, 'y_mm', {C.y_mm}, 'z_mm', {C.z_mm}, 'sprung', {C.sprung}, 'corner', {C.corner}, 'tag', {C.tag});
% static corner weights, DERIVED from the total mass, the CG and the wheel-centre rows (rigid car on level ground)
L = car.geometry.wheelbase_m * 1000; yF = cornerY(C, 'FL', 'FR'); yR = cornerY(C, 'RL', 'RR');
mF = P.total_kg * P.frontFraction; mR = P.total_kg - mF;
cw = [mF * (0.5 + P.cg_mm(2) / yF), mF * (0.5 - P.cg_mm(2) / yF), mR * (0.5 + P.cg_mm(2) / yR), mR * (0.5 - P.cg_mm(2) / yR)];
if any(isnan([yF yR])), gaps{end + 1} = sprintf('%s: corner weights need the four wheel-assembly rows (corner FL FR RL RR)', label); end
np = nnz(strcmp({C.tag}, 'PLACEHOLDER'));
if np > 0, gaps{end + 1} = sprintf('%s: %d of %d mass rows are PLACEHOLDER estimates (%.1f kg)', label, np, numel(C), sum([C(strcmp({C.tag}, 'PLACEHOLDER')).mass_kg])); end
R = struct('label', label, 'total_kg', P.total_kg, 'car_kg', P.car_kg, 'driver_kg', P.driver_kg, 'cg_mm', P.cg_mm, 'frontFraction', P.frontFraction, ...
    'cgHeight_m', P.cgHeight_m, 'Izz_kgm2', P.Izz_kgm2, 'sprung_kg', P.sprung_kg, 'unsprung_kg', P.unsprung_kg, 'wheelbase_mm', L, ...
    'track_mm', [yF yR], 'cornerWeights_kg', cw, 'cornerNote', 'DERIVED here: total x front fraction, split left / right by the lateral CG over the track of the wheel-centre rows', ...
    'nPlaceholder', np, 'rows', {T}, 'gaps', {gaps});
end

function t = cornerY(C, a, b)
i = find(strcmpi({C.corner}, a), 1); j = find(strcmpi({C.corner}, b), 1);
if isempty(i) || isempty(j), t = NaN; else, t = C(i).y_mm - C(j).y_mm; end
end

function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
