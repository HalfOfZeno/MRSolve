function V = viewLayoutMass(out)
%VIEWLAYOUTMASS View payload of the stage 'layoutMass' (stageLayoutMass, or the MR003A car-record import
% stageImportCarMass of the import2 solveline), schema 1 (15 Nov 2026; car record fields 20 Nov 2026): what the Mass &
% layout page (dashboard M5) draws.
%
%   V = viewLayoutMass(out)     out = stageLayoutMass / stageImportCarMass output
% V (mm, deg, kg, m, N m/deg, points)
%   .schema 1 .stage 'layoutMass' .specId .specHash .mode
%   .stations  .v (dxD dzH dFH dMH lean gE L dd) .source
%   .keyX      named X stations: bulkhead, front hoop, main hoop base, rear post, diff, rear axle (NaN = not stated)
%   .rules     table rows as a struct array: rule check value limit sense pass kind margin (with tolerance)
%              + .passAsDrawn
%   .nFail .nFailAsDrawn
%   .mass      per aero config: config total_kg frontFraction cgHeight_m Izz_kgm2
%   .frame     row mass_kg K_NmPerDeg; .frameFE K_NmPerDeg mass_kg
%   .unsprung  total_kg front_kg rear_kg
%   .halfShaft travel_mm articulation_deg plunge_mm planAngle_deg elevationStatic_deg maxArticulation_deg plungeRange_mm
%              limits (articulationMax_deg articulationReport_deg plungeMax_mm) cvOk (false also when not stated)
%              known (the half-shaft record exists)
%   .optimize  [] (evaluate mode) or: v cop predicted_pts predictedRef_pts direct (before / after points) mass
%              K_NmPerDeg wheelbase_m feasible surface (nSamples rmsLoo_pts holdOut) moves (struct array) lines
%   .needs
%   .record    [] for a layout run; for the car-record import: .car .loadCaseCar (mass rows, totals, CG, front fraction,
%              corner weights) .massCheck .massNotes .mismatch .cadParts .gaps .files .frameRow .stationsSource
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'layoutMass', 'specId', char(out.specId), 'specHash', char(out.specHash), 'mode', char(out.mode));
V.stations = out.stations;
if isfield(out, 'keyX')
    V.keyX = out.keyX;
else
    S = out.S;
    V.keyX = struct('bulkhead', S.bh.x, 'frontHoop', S.fh.x, 'mainHoopBase', S.mh.x, 'rearPost', S.post.x, ...
        'diff', S.diff.x, 'rearAxle', S.L);
end
T = out.rules; A = out.rulesAsDrawn;
rr = table2struct(T(:, intersect({'rule', 'check', 'value', 'limit', 'sense', 'pass', 'kind', 'margin'}, T.Properties.VariableNames, 'stable')));
for k = 1:numel(rr)
    j = find(strcmp(A.check, rr(k).check), 1);
    rr(k).passAsDrawn = ~isempty(j) && A.pass(j);
end
V.rules = rr;
bad = @(t) nnz(~t.pass & ismember(t.kind, {'gate', 'pack'}));
V.nFail = bad(T); V.nFailAsDrawn = bad(A);
V.mass = rmfield(out.mass, intersect(fieldnames(out.mass), {'Ixx_kgm2', 'Iyy_kgm2'}));
V.frame = out.frame; V.frameFE = out.frameFE; V.unsprung = out.unsprung;
h = out.halfShaft; cv = h.cvLimits;
V.halfShaft = struct('travel_mm', h.travel_mm, 'articulation_deg', h.articulation_deg, 'plunge_mm', h.plunge_mm, ...
    'planAngle_deg', h.planAngle_deg, 'elevationStatic_deg', h.elevationStatic_deg, ...
    'maxArticulation_deg', h.maxArticulation_deg, 'plungeRange_mm', h.plungeRange_mm, ...
    'limits', struct('articulationMax_deg', cv.articulationMax_deg, 'articulationReport_deg', cv.articulationReport_deg, ...
        'plungeMax_mm', cv.plungeMax_mm), ...
    'cvOk', h.maxArticulation_deg <= cv.articulationMax_deg && all(abs(h.plungeRange_mm) <= cv.plungeMax_mm), ...
    'known', ~isempty(h.travel_mm));
V.optimize = [];
if isfield(out, 'optimize') && ~isempty(out.optimize)
    o = out.optimize;
    mv = struct([]);
    if istable(o.moves) && height(o.moves) > 0, mv = table2struct(o.moves); end
    V.optimize = struct('v', o.v, 'cop', o.cop, 'predicted_pts', o.predicted_pts, 'predictedRef_pts', o.predictedRef_pts, ...
        'direct', o.direct, 'mass', o.mass, 'K_NmPerDeg', o.K_NmPerDeg, 'wheelbase_m', o.wheelbase_m, ...
        'feasible', o.feasible, 'surface', rmfield(o.surface, intersect(fieldnames(o.surface), {'lo', 'hi', 'file'})), ...
        'moves', mv, 'lines', {o.lines});
end
V.needs = out.needs;
V.record = [];
if isfield(out, 'car')
    V.record = struct('car', out.car, 'loadCaseCar', {out.loadCaseCar}, 'massCheck', {out.massCheck}, 'massNotes', {out.massNotes}, ...
        'mismatch', out.mismatch, 'cadParts', {out.cadParts}, 'gaps', {out.gaps}, 'files', out.files, 'frameRow', out.frameRow, ...
        'stationsSource', out.stations.source);
end
end
