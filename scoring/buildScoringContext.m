function ctx = buildScoringContext(opts)
%BUILDSCORINGCONTEXT Assemble the sealed FS 2027 scoring context that fsScoreCar scores every car against.
%
%   ctx = buildScoringContext()          TminSource 'FSAA26-CV' (needs opts.fsaaLayouts + opts.refCar, see below)
%   ctx = buildScoringContext(opts)
%
% This is the ONLY place the scoring inputs are read from disk; fsScoreCar reads nothing. Save the result with
% saveScoringContext (data/scoring/<ctx.name>.mat + .json provenance sidecar).
%
% OPTS (all optional; unknown fields are an error)
%   .root          repository root (default: the folder above scoring/)
%   .TminSource    'FSAA26-CV' (default) | 'legacy-FSG26-scaled'
%                    'FSAA26-CV': Acceleration / Skidpad Tmin = FS Alpe Adria 2026 combustion-class (CV) winners, read
%                       from .cvTminFile (fixed rule geometry, D 4 / D 5, so they transfer directly); Autocross /
%                       Endurance Tmin = the FSAA26 CV times carried onto the scoring ensemble by fsaaCourseCorrection
%                       (needs .fsaaLayouts and .refCar; errors 'fsaaCourseCorrection:noLayout' without them).
%                    'legacy-FSG26-scaled': the frozen MR003..MR005F Tmin from .tminFile (FSG 2026 EV-class winners for
%                       Acceleration / Skidpad, Autocross / Endurance = MR002E sim time / mean sim-to-winner ratio,
%                       tests/dev/dev_mr003_stage1j.m lines 15-18). fidelity 'legacy' reproduces the baseline on it.
%   .surfaceFile   default 'reports/MR003/stage1i_surface.mat' (ctx.tracks = its ctx.tracks, ctx.Vc = its Vc)
%   .tminFile      default 'reports/MR003/stage1j.mat' (its Tmin = the legacy Tmin; kept in BOTH modes as ctx.stretch)
%   .cvTminFile    default 'data/scoring/FSAA26_CV_Tmin.csv', columns event, tmin_s, team, classified, time_basis,
%                  source, status, retrieved (one row per event: accel / skid / AX / endurance, any common spelling)
%   .fsaaLayouts   struct .autocross / .endurance (lap_sim tracks of the FSAA 2026 courses), .enduranceLaps
%   .refCar        reference car for the course correction (simulated as given)
%   .efficiencyFile  optional .mat holding EFmin (s^2 kg, D 9.4 best Efficiency Factor of the field), e.g.
%                  reports/MR003/stage5.mat; default '' -> ctx.efficiency.EFmin = NaN (Efficiency not scored)
%   Relative paths are relative to .root.
%
% CTX (units: s, m/s, N m/deg, points)
%   .version 'FS2027_ctx_v1' (schema)  .name (file stem)  .TminSource  .eventNames {Acceleration Skidpad Autocross Endurance}
%   .Tmin 1x4 s     reference times on fsScoreCar's time basis: [accel run, skidpad run, mean AX lap on the ensemble,
%                   mean Endurance LAP on the ensemble]
%   .stretch        .Tmin 1x4 s = the legacy FSG26-EV-based Tmin, .name: a reported stretch benchmark (S.stretch)
%   .Vc             m/s: grip-calibration speed(s) of ayCalibration (MR002E 90 % cornering speed, stage 1i)
%   .tracks         .autocross / .endurance: 1 x 6 cells of rule-course lap_sim tracks (the MR003 stage-1i ensemble)
%   .rules          FS 2027 D 9.1.1 constants (Pmax, TmaxFactor, PminFraction), cap clause
%   .efficiency     FS 2027 D 9.4 constants (Pmax 75, EFmaxFactor 2, fuel correction, race distance) + EFmin
%   .barSearch      .box_NmPerDeg [front lo hi; rear lo hi] (carRegistry setup.arb* at build time),
%                   .legacyFineV_mps 15 (bestArbMMM's default speed, used by the legacy 'fine' branch only)
%   .scoringCar     conventions applied to every scored car: aero config 'full', rigid compliance, 14400 rpm redline,
%                   no launch / traction control (mr005Score)
%   .provenance     source files (path, bytes, modified, md5), build time, how Tmin / Vc / tracks were derived (NOT hashed)
%   .hash           scoringContextHash(ctx) - the seal fsScoreCar checks
if nargin < 1 || isempty(opts), opts = struct(); end
if ~isstruct(opts), error('buildScoringContext:opts', 'opts must be a struct.'); end
known = {'root', 'TminSource', 'surfaceFile', 'tminFile', 'cvTminFile', 'fsaaLayouts', 'refCar', 'efficiencyFile'};
bad = setdiff(fieldnames(opts), known);
if ~isempty(bad), error('buildScoringContext:opts', 'Unknown option(s): %s. Known: %s.', strjoin(bad, ', '), strjoin(known, ', ')); end
root = getfield_or(opts, 'root', fileparts(fileparts(mfilename('fullpath'))));
src = getfield_or(opts, 'TminSource', 'FSAA26-CV');
if ~ischar(src) && ~isstring(src), error('buildScoringContext:TminSource', 'TminSource must be text.'); end
src = char(src);
if ~any(strcmp(src, {'FSAA26-CV', 'legacy-FSG26-scaled'}))
    error('buildScoringContext:TminSource', 'TminSource must be ''FSAA26-CV'' or ''legacy-FSG26-scaled'' (got ''%s'').', src);
end
fSurf = absPath(root, getfield_or(opts, 'surfaceFile', fullfile('reports', 'MR003', 'stage1i_surface.mat')));
fTmin = absPath(root, getfield_or(opts, 'tminFile', fullfile('reports', 'MR003', 'stage1j.mat')));
fEff = getfield_or(opts, 'efficiencyFile', '');

% ---------------------------------------------------------------- courses + calibration speed (stage 1i)
L = loadVars(fSurf, {'ctx', 'Vc'}, {'aF', 'aR'});
if ~isstruct(L.ctx) || ~isfield(L.ctx, 'tracks') || ~isstruct(L.ctx.tracks) ...
        || ~isfield(L.ctx.tracks, 'autocross') || ~isfield(L.ctx.tracks, 'endurance') ...
        || ~iscell(L.ctx.tracks.autocross) || ~iscell(L.ctx.tracks.endurance) ...
        || isempty(L.ctx.tracks.autocross) || isempty(L.ctx.tracks.endurance)
    error('buildScoringContext:tracks', '%s: ctx.tracks.autocross / .endurance must be non-empty cells of tracks.', fSurf);
end
Vc = L.Vc;
if ~isnumeric(Vc) || isempty(Vc) || any(~isfinite(Vc(:))) || any(Vc(:) <= 0)
    error('buildScoringContext:Vc', '%s: Vc must be positive finite speed(s), m/s.', fSurf);
end

% ---------------------------------------------------------------- legacy Tmin (stage 1j) - scoring Tmin or stretch
J = loadVars(fTmin, {'Tmin'}, {'TE', 'Vc'});
TminLegacy = reshape(J.Tmin, 1, []);
if numel(TminLegacy) ~= 4 || any(~isfinite(TminLegacy)) || any(TminLegacy <= 0)
    error('buildScoringContext:Tmin', '%s: Tmin must be 4 positive finite times (s).', fTmin);
end
Twin = [3.369 4.678];   % FSG 2026 Acceleration / Skidpad winners (EV class), dev_mr003_stage1j.m line 18
if ~isequal(TminLegacy(1:2), Twin)
    error('buildScoringContext:Tmin', '%s: Tmin(1:2) = %s, expected the FSG26 winners %s - not the stage-1j Tmin.', fTmin, mat2str(TminLegacy(1:2), 6), mat2str(Twin));
end
der = struct('Twin_s', Twin, 'TwinSource', 'FSG 2026 Acceleration / Skidpad winning times (EV class: FSG is electric-only since 2024)', ...
    'formula', 'Tmin = [Twin, TE(3:4) / kq], kq = mean(TE(1:2) ./ Twin), TE = MR002E full-aero sim times (own bestArbMMM bars) on this ensemble', ...
    'script', 'tests/dev/dev_mr003_stage1j.m lines 14-18 (re-run identically by dev_mr003_stage1j2.m line 16; re-saved by dev_mr003_stage1l.m line 27)', ...
    'TE_s', [], 'kq', NaN, 'checked', false);
if isfield(J, 'TE')
    TE = reshape(J.TE, 1, []); kq = mean(TE(1:2) ./ Twin); Tae = TE(3:4) / kq;
    if numel(TE) ~= 4 || max(abs(Tae - TminLegacy(3:4)) ./ TminLegacy(3:4)) > 1e-12
        error('buildScoringContext:Tmin', '%s: Tmin(3:4) %s does not follow from the stored TE %s by the stage-1j formula.', fTmin, mat2str(TminLegacy(3:4), 8), mat2str(TE, 8));
    end
    der.TE_s = TE; der.kq = kq; der.checked = true;
end
if isfield(J, 'Vc') && ~isequal(J.Vc, Vc)
    error('buildScoringContext:Vc', 'Vc differs between %s (%s) and %s (%s).', fSurf, mat2str(Vc), fTmin, mat2str(J.Vc));
end

% ---------------------------------------------------------------- scoring Tmin by source
srcFiles = {fSurf, 'stage-1i surface: ensemble courses ctx.tracks, calibration speed Vc'; fTmin, 'stage-1j: legacy Tmin'};
tminProv = struct('source', src, 'legacy', der);
switch src
    case 'legacy-FSG26-scaled'
        Tmin = TminLegacy; name = 'FS2027_ctx_v1_legacyFSG26';
    case 'FSAA26-CV'
        fCsv = absPath(root, getfield_or(opts, 'cvTminFile', fullfile('data', 'scoring', 'FSAA26_CV_Tmin.csv')));
        [Tcv, basis, rows] = readCvTmin(fCsv);
        srcFiles(end + 1, :) = {fCsv, 'FS Alpe Adria 2026 CV-class winning times'};
        [Tae, corr] = fsaaCourseCorrection(Tcv(3:4), basis(3:4), L.ctx.tracks, getfield_or(opts, 'fsaaLayouts', []), getfield_or(opts, 'refCar', []));
        Tmin = [Tcv(1:2), Tae]; name = 'FS2027_ctx_v1';
        tminProv.cv = struct('rows', rows, 'basis', {basis}, 'courseCorrection', corr, ...
            'note', 'Acceleration / Skidpad: FSAA26 CV winners as is (rule geometry). Autocross / Endurance: FSAA26 CV times x (reference-car sim time on the ensemble / on the FSAA26 layout).');
end

% ---------------------------------------------------------------- efficiency constant (optional)
EFmin = NaN; effNote = 'EFmin not supplied (opts.efficiencyFile): Efficiency (D 9.4) is not scored.';
if ~isempty(fEff)
    fEff = absPath(root, fEff); E = loadVars(fEff, {'EFmin'}, {});
    EFmin = E.EFmin;
    if ~isscalar(EFmin) || ~isfinite(EFmin) || EFmin <= 0, error('buildScoringContext:EFmin', '%s: EFmin must be a positive finite scalar (s^2 kg).', fEff); end
    effNote = sprintf('EFmin from %s (dev_mr003_stage5.m line 17: Endurance Tmin x laps, squared, x MR002E model fuel mass - a placeholder level, not field data).', fEff);
    srcFiles(end + 1, :) = {fEff, 'EFmin'};
end

% ---------------------------------------------------------------- ARB search box (carRegistry at build time)
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
box = [bnd('setup.arbFront_NmPerDeg'); bnd('setup.arbRear_NmPerDeg')];
if ~isequal(size(box), [2 2]) || any(~isfinite(box(:))) || any(box(:, 2) <= box(:, 1))
    error('buildScoringContext:barBox', 'carRegistry ARB bounds are not a valid [lo hi] pair per axle.');
end

% ---------------------------------------------------------------- assemble (field order is part of the hash)
ctx = struct();
ctx.version = 'FS2027_ctx_v1';
ctx.name = name;
ctx.TminSource = src;
ctx.eventNames = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
ctx.Tmin = Tmin;
ctx.timeBasis = {'run (75 m, D 4)', 'run (one timed circle, D 5)', 'mean lap over ctx.tracks.autocross', 'mean LAP over ctx.tracks.endurance'};
ctx.stretch = struct('name', 'FSG 2026 EV-class winners (legacy FSG26-scaled Tmin): stretch benchmark', 'Tmin', TminLegacy);
ctx.Vc = Vc;
ctx.tracks = L.ctx.tracks;
ctx.rules = struct('ruleset', 'Formula Student Rules 2027', 'clause', 'D 9.1.1, Table 1, Table 9', ...
    'Pmax', [50 50 100 250], 'TmaxFactor', [1.7 1.35 1.4 1.5], 'PminFraction', [0.05 0.05 0.1 0.1], ...
    'capClause', 'A 1.2.8: official event score capped at Pmax (pointsCapped); pointsUncapped keeps the formula below Tmin');
ctx.efficiency = struct('clause', 'D 9.4', 'Pmax', 75, 'EFmaxFactor', 2, 'fuelType', '98RON gasoline', 'fuelCorrection', 1, ...
    'raceDistance_m', 22000, 'EFmin', EFmin, 'note', effNote);
ctx.barSearch = struct('box_NmPerDeg', box, 'boxSource', 'carRegistry setup.arbFront_NmPerDeg / setup.arbRear_NmPerDeg', ...
    'legacyFineV_mps', 15, 'legacyFineNote', 'bestArbMMM default speed: the ''fine'' branch of mr005fScore (fidelity legacy only)');
ctx.scoringCar = struct('aeroConfig', 'full', 'complianceModel', 'rigid', 'redline_rpm', 14400, 'removeDriverControl', true, ...
    'note', 'mr005Score conventions: full aero (neutral CoP), rigid links, 14400 rpm scoring redline, no launch / traction control');

% ---------------------------------------------------------------- provenance (not hashed)
files = struct('path', {}, 'role', {}, 'bytes', {}, 'modified', {}, 'md5', {});
for i = 1:size(srcFiles, 1), files(end + 1) = fileInfo(srcFiles{i, 1}, srcFiles{i, 2}); end %#ok<AGROW>
box0 = [];
if isfield(L, 'aF') && isfield(L, 'aR'), box0 = [reshape(L.aF, 1, []); reshape(L.aR, 1, [])]; end
ctx.provenance = struct('builtBy', 'buildScoringContext', 'builtAt', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'matlab', version, 'root', root, 'sources', files, 'Tmin', tminProv, ...
    'Vc', 'stage 1i: 90 % time-weighted cornering speed of the MR002E full-aero bench Endurance lap (|lat g| > half its max), dev_mr003_stage1i.m lines 20-27', ...
    'tracks', 'stage 1i: pointsContext robust.n = 6 rule courses per event (trackEnsemble seed 1000 + k), calibrated to the MR002E full-aero bench car, dev_mr003_stage1i.m line 19', ...
    'barBoxStage1i', box0, 'barBoxMatchesStage1i', isequal(box0, box));
ctx.hash = scoringContextHash(ctx);
end

% =====================================================================================================================
function p = absPath(root, p)
p = char(p);
if isempty(regexp(p, '^([A-Za-z]:[\\/]|[\\/])', 'once')), p = fullfile(root, p); end
end

function S = loadVars(f, need, optional)
% load the named variables, ERROR if a required one is missing (load() only warns)
if ~isfile(f), error('buildScoringContext:file', 'File not found: %s', f); end
w = whos('-file', f); have = {w.name};
miss = setdiff(need, have);
if ~isempty(miss), error('buildScoringContext:file', '%s lacks variable(s): %s', f, strjoin(miss, ', ')); end
S = load(f, need{:}, optional{ismember(optional, have)});
end

function [T, basis, rows] = readCvTmin(f)
if ~isfile(f)
    error('buildScoringContext:csv', 'CV Tmin file not found: %s (columns event,tmin_s,team,classified,time_basis,source,status,retrieved).', f);
end
C = readtable(f, 'FileType', 'text', 'Delimiter', ',', 'TextType', 'char', 'DatetimeType', 'text');
cols = {'event', 'tmin_s', 'team', 'classified', 'time_basis', 'source', 'status', 'retrieved'};
miss = setdiff(cols, C.Properties.VariableNames);
if ~isempty(miss), error('buildScoringContext:csv', '%s lacks column(s): %s', f, strjoin(miss, ', ')); end
alias = {{'accel', 'acceleration'}, {'skid', 'skidpad'}, {'ax', 'autocross'}, {'end', 'endurance', 'endu'}};
T = nan(1, 4); basis = cell(1, 4);
rows = struct('event', {}, 'tmin_s', {}, 'team', {}, 'classified', {}, 'time_basis', {}, 'source', {}, 'status', {}, 'retrieved', {});
for e = 1:4
    hit = find(ismember(lower(strtrim(txt(C.event))), alias{e}));
    if numel(hit) ~= 1, error('buildScoringContext:csv', '%s: expected exactly one row for event %s, found %d.', f, alias{e}{end}, numel(hit)); end
    t = C.tmin_s(hit); if iscell(t), t = str2double(t); end
    if ~isscalar(t) || ~isfinite(t) || t <= 0, error('buildScoringContext:csv', '%s: tmin_s of %s is not a positive time.', f, alias{e}{end}); end
    T(e) = t;
    b = lower(txt(C.time_basis(hit)));
    if contains(b, 'total'), basis{e} = 'total';
    elseif contains(b, 'lap') || contains(b, 'run') || contains(b, 'best'), basis{e} = 'lap';
    else, error('buildScoringContext:csv', '%s: time_basis "%s" of %s is not recognised (expect lap / run / best / total).', f, b, alias{e}{end});
    end
    if e <= 2 && strcmp(basis{e}, 'total'), error('buildScoringContext:csv', '%s: %s must be a single-run time.', f, alias{e}{end}); end
    r = struct();
    for k = 1:numel(cols), v = C.(cols{k})(hit); if strcmp(cols{k}, 'tmin_s'), r.(cols{k}) = t; else, r.(cols{k}) = txt(v); end, end
    rows(end + 1) = r; %#ok<AGROW>
end
end

function s = txt(v)
% one table cell / column as text (char for a single value, cellstr for a column)
if iscell(v) && numel(v) == 1, v = v{1}; end
if iscell(v), s = cellfun(@txt, v, 'UniformOutput', false); return, end
if isstring(v), s = char(v);
elseif isnumeric(v) || islogical(v), s = num2str(v);
elseif isa(v, 'datetime'), s = char(v);
else, s = char(v);
end
end

function s = fileInfo(f, role)
d = dir(f);
fid = fopen(f, 'r');
if fid < 0, error('buildScoringContext:file', 'Cannot open %s', f); end
b = fread(fid, Inf, '*uint8'); fclose(fid);
md = java.security.MessageDigest.getInstance('MD5'); md.update(b);
s = struct('path', f, 'role', role, 'bytes', d.bytes, 'modified', char(datetime(d.datenum, 'ConvertFrom', 'datenum', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'md5', lower(reshape(dec2hex(typecast(md.digest(), 'uint8'))', 1, [])));
end
