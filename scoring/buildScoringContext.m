function ctx = buildScoringContext(opts)
%BUILDSCORINGCONTEXT Assemble the sealed FS 2027 scoring context that fsScoreCar scores every car against.
%
%   ctx = buildScoringContext()          default: FS Alpe Adria 2026 CV-class winners (TminSource 'FSAA26-CV')
%   ctx = buildScoringContext(opts)
%
% This is the ONLY place the scoring inputs are read from disk; fsScoreCar / fsScoreTimes read nothing. Save the result
% with saveScoringContext (data/scoring/<ctx.name>.mat + .json provenance sidecar). Build time: legacy ~seconds;
% FSAA26-CV ~1-3 min (one reference-car QSS lap on every scoring course).
%
% OPTS (all optional; unknown fields are an error; an option of the other TminSource is an error)
%   .root          repository root (default: the folder above scoring/)
%   .TminSource    'FSAA26-CV' (default) | 'legacy-FSG26-scaled'
%   .name          file stem / label (default 'FS2027_ctx_v2b' (aeroCop 'car'), 'FS2027_ctx_v2' (FSAA26-CV with aeroCop
%                  'staticWeight') or 'FS2027_ctx_v2_legacyFSG26')
%   .Vc            grip-calibration speed(s), m/s, replacing the stage-1i Vc (16 Nov 2026, L-S6-vcCurve: a CURVE of
%                  the time-weighted cornering-speed percentiles, tests/results/s6_vc_job.m); requires .VcSource (text)
%   .barSearchV_mps  bar-search speed(s) written to ctx.barSearch.V_mps (fsScoreCar uses them instead of the ends of Vc)
%   .aeroCop       aero balance of every scored car (scoring/scoringCop): 'car' (default for FSAA26-CV: the car's own
%                  CoP_front_frac, ledger L-S5-aeroCop) | 'staticWeight' (the static front weight fraction; the only
%                  value of the legacy source). 'staticWeight' leaves ctx.scoringCar exactly as before 15 Nov 2026,
%                  so FS2027_ctx_v2 rebuilds to its old hash.
%   .surfaceFile   default 'reports/MR003/stage1i_surface.mat': its ctx.tracks = the GENERATED courses (stage-1i
%                  ensemble, 6 per event), its Vc = the grip-calibration speed. Both sources use it.
%   --- 'legacy-FSG26-scaled' only
%   .tminFile      default 'reports/MR003/stage1j.mat' (its Tmin = the frozen MR003..MR005F Tmin, also the stretch)
%   --- 'FSAA26-CV' only
%   .cvTminFile    default 'data/scoring/FSAA26_CV_Tmin.csv'  (event,tmin_s,team,classified,time_basis,source,status,
%                  retrieved; one row each accel / skid / AX / endurance; Endurance time_basis must be 'total')
%   .pmaxFile      default 'data/scoring/FSAA26_CV_Pmax.csv'  (event,pmax,basis,source; rows Acceleration, Skidpad,
%                  Autocross, Endurance, Efficiency required; BusinessPlan, CostManufacturing, EngineeringDesign kept)
%   .stretchTminFile  default 'data/scoring/FSG26_EV_Tmin.csv' (same columns as cvTminFile)
%   .trackLibrary  default 'data/tracks' (index.csv + <source>/<slug>.csv/.json, loaded by track/real/real_track_set)
%   .realTiers     default {'A'}: library tiers that form the REAL course pools (and the speed anchor pool)
%   .realWeight    default 0.5: share of the real courses in each AX / END event score (generated: 1 - realWeight)
%   .refCar        reference car of the Tmin transfer, default carMR002Eref(); ctx.scoringCar conventions are applied,
%                  then it is lapped as given (QSS, n_loops 1, no bar solve, no ayCalibration)
%   .axSpeedRatio  winner AX / END average-speed ratio on one layout, default 0.99 (FSG 2026 same-layout median);
%                  mutually exclusive with .fsaaAxCourseLength_m
%   .fsaaAxCourseLength_m  if given, axSpeedRatio = (L / T_AX,FSAA) / v_FSAA,END (FSAA's own AX pace); default [] (the
%                  FSAA 2026 AX course length is not published)
%   .stretchAxSpeedRatio   default 0.99 (same evidence) for the FSG26 stretch benchmark
%   .enduranceDistance_m   default 22000 (FS 2027 D 7.1 ~22 km): Endurance anchor distance AND D 9.4 race distance
%   --- both
%   .efficiencyFile  optional .mat holding EFmin (s^2 kg, D 9.4 best Efficiency Factor of the field); default '' ->
%                  ctx.efficiency.EFmin = NaN (Efficiency not scored)
%   Relative paths are relative to .root.
%
% TMIN (FSAA26-CV; formulas in scoring/fsTminTransfer.m)
%   Acceleration / Skidpad: the CV winners' times as is (fixed D 4 / D 5 layouts).
%   Endurance, every course X (real and generated):  Tmin(X) = L(X) / vWin(X),
%       vWin(X) = vAnchor * vRef(X) / vRefPool,  vAnchor = enduranceDistance / T_END,total = 22 km / 1346.517 s,
%       vRef = reference car's QSS average speed (timed length / lap time), vRefPool = index.csv-weighted mean of vRef
%       over the real Endurance pool.
%   Autocross, every course X: vWin,AX(X) = vAnchor * axSpeedRatio * vRef(X) / vRefPool (the END pool).
%   Stretch (FSG 2026 EV winners, FSG26_EV_Tmin.csv): the same with vAnchor = 22 km / T_END,FSG26, stretchAxSpeedRatio,
%   and the FS 2027 Table 1 maxima.
%
% CTX (units: s, m, m/s, N m/deg, points)
%   .version 'FS2027_ctx_v2' (schema)  .name  .TminSource  .scoringMode 'perCourse' (CV) | 'meanLap' (legacy)
%   .eventNames {Acceleration Skidpad Autocross Endurance}
%   .Tmin 1x4 s     meanLap: [accel run, skidpad run, mean AX run, mean END LAP] (legacy); perCourse: [accel skid NaN NaN]
%   .courseTmin     .autocross 1 x nA, .endurance 1 x nE s, one per course of .tracks (NaN in meanLap mode)
%   .Pmax           .dynamic 1x4, .efficiency, .static (struct, informational), .source: the per-event maxima scored
%   .timeBasis      text per event
%   .stretch        .name .TminSource .scoringMode .Tmin .courseTmin .Pmax (1x4) .PmaxSource: the stretch benchmark
%   .Vc             m/s: grip-calibration speed(s) of ayCalibration (MR002E 90 % cornering speed, stage 1i)
%   .tracks         .autocross / .endurance: 1 x n cells of lap_sim tracks (real first, then generated)
%   .courses        .autocross / .endurance: .slug, .name, .kind ('real'|'generated'), .tier, .poolWeight (within the
%                   real pool), .weight (scoring weight, sums to 1), .length_m (timed), .vRef_mps, .vWin_mps,
%                   .stretchVWin_mps (NaN where not used)
%   .realWeight     share of the real courses (legacy: 0)
%   .transfer       the Tmin transfer constants and checks (reference car hash, anchors, ratios, evidence)
%   .rules          FS 2027 D 9.1.1 factors (TmaxFactor, PminFraction), Table 1 maxima (reference), cap clause
%   .efficiency     FS 2027 D 9.4 constants (EFmaxFactor 2, fuel correction, race distance) + EFmin
%   .barSearch      .box_NmPerDeg [front lo hi; rear lo hi] (carRegistry setup.arb*), .legacyFineV_mps 15
%   .scoringCar     conventions applied to every scored car AND the reference car (mr005Score)
%   .provenance     source files (path, bytes, modified, md5), build time, derivation notes, CSV rows (NOT hashed)
%   .hash           scoringContextHash(ctx) - the seal fsScoreCar checks
if nargin < 1 || isempty(opts), opts = struct(); end
if ~isstruct(opts) || ~isscalar(opts), error('buildScoringContext:opts', 'opts must be a scalar struct.'); end
common = {'root', 'TminSource', 'name', 'surfaceFile', 'efficiencyFile', 'aeroCop', 'Vc', 'barSearchV_mps', 'VcSource'};
legacyOnly = {'tminFile'};
cvOnly = {'cvTminFile', 'pmaxFile', 'stretchTminFile', 'trackLibrary', 'realTiers', 'realWeight', 'refCar', ...
    'axSpeedRatio', 'fsaaAxCourseLength_m', 'stretchAxSpeedRatio', 'enduranceDistance_m'};
bad = setdiff(fieldnames(opts), [common, legacyOnly, cvOnly]);
if ~isempty(bad), error('buildScoringContext:opts', 'Unknown option(s): %s. Known: %s.', strjoin(bad, ', '), strjoin([common, legacyOnly, cvOnly], ', ')); end
root = getfield_or(opts, 'root', fileparts(fileparts(mfilename('fullpath'))));
src = getfield_or(opts, 'TminSource', 'FSAA26-CV');
if ~ischar(src) && ~isstring(src), error('buildScoringContext:TminSource', 'TminSource must be text.'); end
src = char(src);
if ~any(strcmp(src, {'FSAA26-CV', 'legacy-FSG26-scaled'}))
    error('buildScoringContext:TminSource', 'TminSource must be ''FSAA26-CV'' or ''legacy-FSG26-scaled'' (got ''%s'').', src);
end
if strcmp(src, 'FSAA26-CV'), wrong = intersect(fieldnames(opts), legacyOnly); else, wrong = intersect(fieldnames(opts), cvOnly); end
if ~isempty(wrong)
    error('buildScoringContext:opts', 'Option(s) %s do not apply to TminSource ''%s''.', strjoin(wrong, ', '), src);
end
cv = strcmp(src, 'FSAA26-CV');
if cv, o = cvOptions(opts); end
fSurf = absPath(root, getfield_or(opts, 'surfaceFile', fullfile('reports', 'MR003', 'stage1i_surface.mat')));
fEff = getfield_or(opts, 'efficiencyFile', '');
sc = struct('aeroConfig', 'full', 'complianceModel', 'rigid', 'redline_rpm', 14400, 'removeDriverControl', true, ...
    'note', 'mr005Score conventions: full aero (neutral CoP), rigid links, 14400 rpm scoring redline, no launch / traction control');
if cv, aeroCop = char(getfield_or(opts, 'aeroCop', 'car')); else, aeroCop = char(getfield_or(opts, 'aeroCop', 'staticWeight')); end
if ~ismember(aeroCop, {'car', 'staticWeight'})
    error('buildScoringContext:aeroCop', 'opts.aeroCop must be ''car'' or ''staticWeight''.');
end
if ~cv && strcmp(aeroCop, 'car')
    error('buildScoringContext:aeroCop', 'The legacy source reproduces the frozen chain bit-for-bit: aeroCop must be ''staticWeight''.');
end
if strcmp(aeroCop, 'car')                       % L-S5-aeroCop (15 Nov 2026): the car's own aero balance is scored
    sc.aeroCop = 'car';
    sc.note = ['mr005Score conventions except the aero balance: full aero at the car''s own CoP (L-S5-aeroCop), ' ...
        'rigid links, 14400 rpm scoring redline, no launch / traction control'];
end
Table1 = struct('dynamic', [50 50 100 250], 'efficiency', 75);   % FS 2027 D 9.1.1 Table 1 (scoring/fsScore2027.m default)

% ---------------------------------------------------------------- generated courses + calibration speed (stage 1i)
L = loadVars(fSurf, {'ctx', 'Vc'}, {'aF', 'aR'});
if ~isstruct(L.ctx) || ~isfield(L.ctx, 'tracks') || ~isstruct(L.ctx.tracks) ...
        || ~isfield(L.ctx.tracks, 'autocross') || ~isfield(L.ctx.tracks, 'endurance') ...
        || ~iscell(L.ctx.tracks.autocross) || ~iscell(L.ctx.tracks.endurance) ...
        || isempty(L.ctx.tracks.autocross) || isempty(L.ctx.tracks.endurance)
    error('buildScoringContext:tracks', '%s: ctx.tracks.autocross / .endurance must be non-empty cells of tracks.', fSurf);
end
genA = reshape(L.ctx.tracks.autocross, 1, []); genE = reshape(L.ctx.tracks.endurance, 1, []);
Vc = L.Vc;
VcNote = '';
if isfield(opts, 'Vc')
    if ~isfield(opts, 'VcSource'), error('buildScoringContext:Vc', 'opts.Vc needs opts.VcSource (where the speeds come from).'); end
    Vc = reshape(opts.Vc, 1, []); VcNote = char(opts.VcSource);
end
if ~isnumeric(Vc) || isempty(Vc) || any(~isfinite(Vc(:))) || any(Vc(:) <= 0)
    error('buildScoringContext:Vc', '%s: Vc must be positive finite speed(s), m/s.', fSurf);
end
srcFiles = {fSurf, 'stage-1i surface: generated courses ctx.tracks, calibration speed Vc'};

if ~cv
    % ============================================================ legacy: frozen stage-1j Tmin, mean lap, Table 1
    fTmin = absPath(root, getfield_or(opts, 'tminFile', fullfile('reports', 'MR003', 'stage1j.mat')));
    [TminLegacy, der] = legacyTmin(fTmin, Vc, fSurf);
    srcFiles(end + 1, :) = {fTmin, 'stage-1j: legacy Tmin'};
    name = getfield_or(opts, 'name', 'FS2027_ctx_v2_legacyFSG26');
    scoringMode = 'meanLap';
    Tmin = TminLegacy; courseTmin = struct('autocross', nan(1, numel(genA)), 'endurance', nan(1, numel(genE)));
    Pmax = struct('dynamic', Table1.dynamic, 'efficiency', Table1.efficiency, 'static', struct(), ...
        'source', 'FS 2027 D 9.1.1 Table 1 (the frozen MR003..MR005-F chain)');
    stretch = struct('name', 'FSG 2026 EV-class winners (legacy FSG26-scaled Tmin): stretch benchmark', 'TminSource', src, ...
        'scoringMode', 'meanLap', 'Tmin', TminLegacy, 'courseTmin', courseTmin, 'Pmax', Table1.dynamic, ...
        'PmaxSource', 'FS 2027 Table 1');
    tracks = struct('autocross', {genA}, 'endurance', {genE});
    courses = struct('autocross', genInfo(genA, 1 / numel(genA)), 'endurance', genInfo(genE, 1 / numel(genE)));
    realWeight = 0;
    transfer = struct('method', 'none: frozen stage-1j Tmin on the mean lap of the stage-1i ensemble');
    raceDistance = 22000;
    timeBasis = {'run (75 m, D 4)', 'run (one timed circle, D 5)', 'mean run over ctx.tracks.autocross', 'mean LAP over ctx.tracks.endurance'};
    tminProv = struct('source', src, 'legacy', der);
else
    % ============================================================ FSAA26-CV: per-course Tmin by reference-car transfer
    if strcmp(aeroCop, 'car'), name = getfield_or(opts, 'name', 'FS2027_ctx_v2b'); else, name = getfield_or(opts, 'name', 'FS2027_ctx_v2'); end
    scoringMode = 'perCourse';
    fCsv = absPath(root, o.cvTminFile); fPm = absPath(root, o.pmaxFile); fSt = absPath(root, o.stretchTminFile);
    lib = absPath(root, o.trackLibrary);
    [Tcv, bCv, rowsCv] = readTminCsv(fCsv);
    [Tst, bSt, rowsSt] = readTminCsv(fSt);
    [Pm, rowsPm] = readPmaxCsv(fPm);
    for b = {{bCv, fCsv}, {bSt, fSt}}
        if ~strcmp(b{1}{1}{4}, 'total')
            error('buildScoringContext:basis', ['%s: the Endurance time_basis must be ''total'' (whole classified event): the ' ...
                'transfer anchor is enduranceDistance / that time.'], b{1}{2});
        end
    end
    srcFiles(end + 1, :) = {fCsv, 'FS Alpe Adria 2026 CV-class winning times (Tmin)'};
    srcFiles(end + 1, :) = {fPm, 'FS Alpe Adria 2026 event maxima (Pmax)'};
    srcFiles(end + 1, :) = {fSt, 'FSG 2026 EV-class winning times (stretch benchmark)'};

    % ---- real courses (track library, tiers, index.csv pool weights); meta replaced by a compact info struct
    [realA, wA0, TA, filesA] = realCourses(lib, 'autocross', o.realTiers);
    [realE, wE0, TE, filesE] = realCourses(lib, 'endurance', o.realTiers);
    if isempty(realE)
        error('buildScoringContext:realTracks', '%s: no real Endurance course of tier(s) %s: the speed anchor pool is empty.', lib, strjoin(o.realTiers, ', '));
    end
    if isempty(realA) && o.realWeight > 0
        error('buildScoringContext:realTracks', '%s: no real Autocross course of tier(s) %s, but realWeight = %g.', lib, strjoin(o.realTiers, ', '), o.realWeight);
    end
    lf = unique([filesA, filesE, {fullfile(lib, 'index.csv')}], 'stable');
    for k = 1:numel(lf), srcFiles(end + 1, :) = {lf{k}, 'track library'}; end %#ok<AGROW>

    % ---- reference car: conventions, then one QSS lap per course (the same chain as the scored car)
    if isempty(o.refCar), refCar = carMR002Eref(); refName = 'carMR002Eref()'; else, refCar = o.refCar; refName = 'opts.refCar'; end
    scRef = sc;                                 % L-S5-aeroCop: the reference car keeps the neutral balance (its CoP is the
    if isfield(scRef, 'aeroCop'), scRef = rmfield(scRef, 'aeroCop'); end   % 0.45 placeholder), so Tmin is unchanged
    rc = fsApplyScoringConventions(refCar, scRef);
    refHash = contentHash(rc);
    tRef = tic;
    [veh, ggv] = fsQssVehicle(rc);
    allA = [realA, genA]; allE = [realE, genE];
    [lenA, vA] = refLaps(allA, veh, ggv); [lenE, vE] = refLaps(allE, veh, ggv);
    tRef = toc(tRef);
    nRA = numel(realA); nRE = numel(realE); nGA = numel(genA); nGE = numel(genE);
    poolE = [wE0, zeros(1, nGE)]; poolA = [wA0, zeros(1, nGA)];

    % ---- anchors and the transfer (scoring/fsTminTransfer.m)
    D = o.enduranceDistance_m;
    vF = D / Tcv(4); vG = D / Tst(4);
    if ~isempty(o.fsaaAxCourseLength_m)
        rAX = (o.fsaaAxCourseLength_m / Tcv(3)) / vF;
        rAXsrc = sprintf('FSAA 2026 own AX pace: (%.6g m / %.6g s) / v_FSAA,END (opts.fsaaAxCourseLength_m)', o.fsaaAxCourseLength_m, Tcv(3));
    else
        rAX = o.axSpeedRatio; rAXsrc = o.axSpeedRatioSource;
    end
    axSet = struct('length_m', lenA, 'vRef_mps', vA); enSet = struct('length_m', lenE, 'vRef_mps', vE, 'poolWeight', poolE);
    [TminA, TminE, tr] = fsTminTransfer(vF, rAX, axSet, enSet);
    [sTminA, sTminE, trS] = fsTminTransfer(vG, o.stretchAxSpeedRatio, axSet, enSet);

    Tmin = [Tcv(1:2), NaN, NaN];
    courseTmin = struct('autocross', TminA, 'endurance', TminE);
    Pmax = struct('dynamic', [Pm.Acceleration, Pm.Skidpad, Pm.Autocross, Pm.Endurance], 'efficiency', Pm.Efficiency, ...
        'static', Pm.static, 'source', 'FS Alpe Adria 2026 event handbook maxima (data/scoring/FSAA26_CV_Pmax.csv)');
    stretch = struct('name', 'FSG 2026 EV-class winners (FSG26_EV_Tmin.csv, reference-car transfer): stretch benchmark', ...
        'TminSource', 'FSG26-EV', 'scoringMode', 'perCourse', 'Tmin', [Tst(1:2), NaN, NaN], ...
        'courseTmin', struct('autocross', sTminA, 'endurance', sTminE), 'Pmax', Table1.dynamic, ...
        'PmaxSource', 'FS 2027 Table 1 (FSG applies the FS rules it publishes; the FSG 2026 handbook maxima were not checked)');
    tracks = struct('autocross', {allA}, 'endurance', {allE});
    rw = o.realWeight;
    wA = [rw * wA0, (1 - rw) * ones(1, nGA) / nGA]; wE = [rw * wE0, (1 - rw) * ones(1, nGE) / nGE];
    if nRA == 0, wA = ones(1, nGA) / nGA; end   % realWeight = 0 was required above when there is no real AX course
    courses = struct('autocross', courseInfo(allA, nRA, TA, poolA, wA, lenA, vA, tr.vWinAX_mps, trS.vWinAX_mps), ...
        'endurance', courseInfo(allE, nRE, TE, poolE, wE, lenE, vE, tr.vWinEND_mps, trS.vWinEND_mps));
    realWeight = rw;
    % same-layout reference ratio (a slug in both real pools, e.g. fsg2023_layout): how much of axSpeedRatio the
    % reference car already explains on one layout (standing start, single run) - a diagnostic, see NOTES
    both = intersect(courses.autocross.slug(1:nRA), courses.endurance.slug(1:nRE), 'stable');
    q = nan(1, numel(both));
    for k = 1:numel(both)
        q(k) = vA(strcmp(courses.autocross.slug, both{k})) / vE(strcmp(courses.endurance.slug, both{k}));
    end
    transfer = struct('method', 'reference-car speed transfer (scoring/fsTminTransfer.m)', ...
        'formulaEND', 'Tmin(X) = L(X) / vWin(X), vWin(X) = vAnchor * vRef(X) / vRefPool, vRefPool = sum_i poolWeight_i vRef(X_i) (real END pool)', ...
        'formulaAX', 'vWin,AX(X) = vAnchor * axSpeedRatio * vRef(X) / vRefPool (vRefPool of the real END pool)', ...
        'formulaFixed', 'Acceleration / Skidpad: Tmin = winner time (fixed D 4 / D 5 layouts)', ...
        'refCar', struct('name', refName, 'hash', refHash, 'chain', 'fsApplyScoringConventions(ctx.scoringCar) -> fsQssVehicle -> lap_sim n_loops 1; no bar solve, no ayCalibration'), ...
        'enduranceDistance_m', D, 'vRefPoolEND_mps', tr.vRefPool_mps, ...
        'main', struct('name', 'FSAA26-CV', 'T_END_total_s', Tcv(4), 'vAnchorEND_mps', vF, 'axSpeedRatio', rAX, ...
            'axSpeedRatioSource', rAXsrc, 'vWinPoolEND_mps', tr.vWinPoolEND_mps), ...
        'stretch', struct('name', 'FSG26-EV', 'T_END_total_s', Tst(4), 'vAnchorEND_mps', vG, 'axSpeedRatio', o.stretchAxSpeedRatio, ...
            'axSpeedRatioSource', 'opts.stretchAxSpeedRatio (FSG 2026 same-layout median)', 'vWinPoolEND_mps', trS.vWinPoolEND_mps), ...
        'axSpeedRatioEvidence', struct('sameLayoutFSG26_median', 0.99, 'separateLayoutsLibrary_median', 0.86, ...
            'source', 'data/tracks/README.md "Tmin transfer" + speed_transfer.csv', ...
            'note', ['0.99 = winner AX / END speed on ONE layout (FSG 2026): a driver / event effect. 0.86 = library AX layouts vs ' ...
            'END layouts (older, tighter AX courses): a LAYOUT effect, which vRef(X) already models - using it would count the layout twice.']), ...
        'diagnostics', struct('impliedFsaaAxCourseLength_m', rAX * vF * Tcv(3), ...
            'impliedFsaaAxCourseLength_note', 'AX course length at which the FSAA AX winner (T_AX) runs at axSpeedRatio x its END pace', ...
            'sameLayoutSlugs', {both}, 'refSameLayoutAxOverEnd', q, ...
            'refSameLayoutNote', 'reference car vRef(AX run) / vRef(END lap) on the same layout; axSpeedRatio / this = the driver-only ratio'));
    raceDistance = D;
    timeBasis = {'run (75 m, D 4)', 'run (one timed circle, D 5)', 'one run per course (ctx.tracks.autocross), weighted points', ...
        'one LAP per course (ctx.tracks.endurance), weighted points'};
    tminProv = struct('source', src, 'cvRows', rowsCv, 'stretchRows', rowsSt, 'pmaxRows', rowsPm, ...
        'referenceLaps_s', tRef, 'realTiers', {o.realTiers}, ...
        'note', ['Acceleration / Skidpad: FSAA26 CV winners as is (rule geometry). Autocross / Endurance: per-course Tmin from the ' ...
        'FSAA26 CV Endurance winner''s average speed, carried to each course by the reference car''s speed ratio. The FSAA26 AX ' ...
        'time (49.515 s) is not used unless opts.fsaaAxCourseLength_m is given (course length unpublished).']);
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
Rg = carRegistry(); bnd = @(p) [Rg.lo(strcmp(Rg.path, p)), Rg.hi(strcmp(Rg.path, p))];
box = [bnd('setup.arbFront_NmPerDeg'); bnd('setup.arbRear_NmPerDeg')];
if ~isequal(size(box), [2 2]) || any(~isfinite(box(:))) || any(box(:, 2) <= box(:, 1))
    error('buildScoringContext:barBox', 'carRegistry ARB bounds are not a valid [lo hi] pair per axle.');
end

% ---------------------------------------------------------------- assemble (field order is part of the hash)
ctx = struct();
ctx.version = 'FS2027_ctx_v2';
ctx.name = char(name);
ctx.TminSource = src;
ctx.scoringMode = scoringMode;
ctx.eventNames = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
ctx.Tmin = Tmin;
ctx.courseTmin = courseTmin;
ctx.Pmax = Pmax;
ctx.timeBasis = timeBasis;
ctx.stretch = stretch;
ctx.Vc = Vc;
ctx.tracks = tracks;
ctx.courses = courses;
ctx.realWeight = realWeight;
ctx.transfer = transfer;
ctx.rules = struct('ruleset', 'Formula Student Rules 2027', 'clause', 'D 9.1.1, Table 1, Table 9', ...
    'TmaxFactor', [1.7 1.35 1.4 1.5], 'PminFraction', [0.05 0.05 0.1 0.1], 'Table1Pmax', Table1.dynamic, ...
    'Table1EfficiencyPmax', Table1.efficiency, ...
    'PmaxNote', 'the scored maxima are ctx.Pmax (event handbook); Table 1 kept for reference / the legacy context', ...
    'capClause', 'A 1.2.8: official event score capped at Pmax (pointsCapped); pointsUncapped keeps the formula below Tmin');
ctx.efficiency = struct('clause', 'D 9.4', 'EFmaxFactor', 2, 'fuelType', '98RON gasoline', 'fuelCorrection', 1, ...
    'raceDistance_m', raceDistance, 'EFmin', EFmin, 'note', effNote);
ctx.barSearch = struct('box_NmPerDeg', box, 'boxSource', 'carRegistry setup.arbFront_NmPerDeg / setup.arbRear_NmPerDeg', ...
    'legacyFineV_mps', 15, 'legacyFineNote', 'bestArbMMM default speed: the ''fine'' branch of mr005fScore (fidelity legacy only)');
if isfield(opts, 'barSearchV_mps'), ctx.barSearch.V_mps = reshape(opts.barSearchV_mps, 1, []); end   % L-S6-vcCurve
ctx.scoringCar = sc;

% ---------------------------------------------------------------- provenance (not hashed)
files = struct('path', {}, 'role', {}, 'bytes', {}, 'modified', {}, 'md5', {});
for i = 1:size(srcFiles, 1), files(end + 1) = fileInfo(srcFiles{i, 1}, srcFiles{i, 2}); end %#ok<AGROW>
box0 = [];
if isfield(L, 'aF') && isfield(L, 'aR'), box0 = [reshape(L.aF, 1, []); reshape(L.aR, 1, [])]; end
ctx.provenance = struct('builtBy', 'buildScoringContext', 'builtAt', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'matlab', version, 'root', root, 'sources', files, 'Tmin', tminProv, ...
    'VcOverride', VcNote, ...
    'Vc', 'stage 1i: 90 % time-weighted cornering speed of the MR002E full-aero bench Endurance lap (|lat g| > half its max), dev_mr003_stage1i.m lines 20-27', ...
    'generatedTracks', 'stage 1i: pointsContext robust.n = 6 rule courses per event (trackEnsemble seed 1000 + k), calibrated to the MR002E full-aero bench car, dev_mr003_stage1i.m line 19', ...
    'barBoxStage1i', box0, 'barBoxMatchesStage1i', isequal(box0, box));
ctx.hash = scoringContextHash(ctx);
end

% =====================================================================================================================
function o = cvOptions(opts)
o = struct();
o.cvTminFile = getfield_or(opts, 'cvTminFile', fullfile('data', 'scoring', 'FSAA26_CV_Tmin.csv'));
o.pmaxFile = getfield_or(opts, 'pmaxFile', fullfile('data', 'scoring', 'FSAA26_CV_Pmax.csv'));
o.stretchTminFile = getfield_or(opts, 'stretchTminFile', fullfile('data', 'scoring', 'FSG26_EV_Tmin.csv'));
o.trackLibrary = getfield_or(opts, 'trackLibrary', fullfile('data', 'tracks'));
o.realTiers = getfield_or(opts, 'realTiers', {'A'});
if ischar(o.realTiers) || isstring(o.realTiers), o.realTiers = cellstr(o.realTiers); end
if ~iscellstr(o.realTiers) || isempty(o.realTiers), error('buildScoringContext:opts', 'realTiers must be a non-empty cellstr, e.g. {''A''}.'); end %#ok<ISCLSTR>
o.realTiers = reshape(o.realTiers, 1, []);
o.realWeight = getfield_or(opts, 'realWeight', 0.5);
if ~isnumeric(o.realWeight) || ~isscalar(o.realWeight) || ~isfinite(o.realWeight) || o.realWeight < 0 || o.realWeight > 1
    error('buildScoringContext:opts', 'realWeight must be a scalar in [0, 1].');
end
o.realWeight = double(o.realWeight);
o.refCar = getfield_or(opts, 'refCar', []);
if ~isempty(o.refCar) && (~isstruct(o.refCar) || ~isscalar(o.refCar)), error('buildScoringContext:opts', 'refCar must be a scalar car struct.'); end
hasR = isfield(opts, 'axSpeedRatio') && ~isempty(opts.axSpeedRatio);
hasL = isfield(opts, 'fsaaAxCourseLength_m') && ~isempty(opts.fsaaAxCourseLength_m);
if hasR && hasL, error('buildScoringContext:opts', 'Give axSpeedRatio OR fsaaAxCourseLength_m, not both.'); end
o.axSpeedRatio = 0.99; o.axSpeedRatioSource = 'default 0.99: FSG 2026 AX / END winner speed ratio on the same layout (median)';
if hasR, o.axSpeedRatio = opts.axSpeedRatio; o.axSpeedRatioSource = 'opts.axSpeedRatio'; end
posScalar(o.axSpeedRatio, 'axSpeedRatio');
o.fsaaAxCourseLength_m = [];
if hasL, o.fsaaAxCourseLength_m = opts.fsaaAxCourseLength_m; posScalar(o.fsaaAxCourseLength_m, 'fsaaAxCourseLength_m'); end
o.stretchAxSpeedRatio = getfield_or(opts, 'stretchAxSpeedRatio', 0.99); posScalar(o.stretchAxSpeedRatio, 'stretchAxSpeedRatio');
o.enduranceDistance_m = getfield_or(opts, 'enduranceDistance_m', 22000); posScalar(o.enduranceDistance_m, 'enduranceDistance_m');
end

function posScalar(x, nm)
if ~isnumeric(x) || ~isscalar(x) || ~isfinite(x) || x <= 0
    error('buildScoringContext:opts', '%s must be a positive finite scalar.', nm);
end
end

function [Tmin, der] = legacyTmin(fTmin, Vc, fSurf)
% the frozen stage-1j Tmin with its consistency checks (Step 1, unchanged)
J = loadVars(fTmin, {'Tmin'}, {'TE', 'Vc'});
Tmin = reshape(J.Tmin, 1, []);
if numel(Tmin) ~= 4 || any(~isfinite(Tmin)) || any(Tmin <= 0)
    error('buildScoringContext:Tmin', '%s: Tmin must be 4 positive finite times (s).', fTmin);
end
Twin = [3.369 4.678];   % FSG 2026 Acceleration / Skidpad winners (EV class), dev_mr003_stage1j.m line 18
if ~isequal(Tmin(1:2), Twin)
    error('buildScoringContext:Tmin', '%s: Tmin(1:2) = %s, expected the FSG26 winners %s - not the stage-1j Tmin.', fTmin, mat2str(Tmin(1:2), 6), mat2str(Twin));
end
der = struct('Twin_s', Twin, 'TwinSource', 'FSG 2026 Acceleration / Skidpad winning times (EV class: FSG is electric-only since 2024)', ...
    'formula', 'Tmin = [Twin, TE(3:4) / kq], kq = mean(TE(1:2) ./ Twin), TE = MR002E full-aero sim times (own bestArbMMM bars) on this ensemble', ...
    'script', 'tests/dev/dev_mr003_stage1j.m lines 14-18 (re-run identically by dev_mr003_stage1j2.m line 16; re-saved by dev_mr003_stage1l.m line 27)', ...
    'TE_s', [], 'kq', NaN, 'checked', false);
if isfield(J, 'TE')
    TE = reshape(J.TE, 1, []); kq = mean(TE(1:2) ./ Twin); Tae = TE(3:4) / kq;
    if numel(TE) ~= 4 || max(abs(Tae - Tmin(3:4)) ./ Tmin(3:4)) > 1e-12
        error('buildScoringContext:Tmin', '%s: Tmin(3:4) %s does not follow from the stored TE %s by the stage-1j formula.', fTmin, mat2str(Tmin(3:4), 8), mat2str(TE, 8));
    end
    der.TE_s = TE; der.kq = kq; der.checked = true;
end
if isfield(J, 'Vc') && ~isequal(J.Vc, Vc)
    error('buildScoringContext:Vc', 'Vc differs between %s (%s) and %s (%s).', fSurf, mat2str(Vc), fTmin, mat2str(J.Vc));
end
end

function [trs, w, T, files] = realCourses(lib, event, tiers)
% real_track_set (track/real) with track.meta replaced by a compact .info (slug, name, tier, confidence, pool weight,
% csv): the geometry and the scoring metadata are hashed, the JSON notes are not; the files go to provenance (md5)
if ~isfile(fullfile(lib, 'index.csv')), error('buildScoringContext:realTracks', 'Track library index not found: %s', fullfile(lib, 'index.csv')); end
[trs, w, T] = real_track_set(lib, event, tiers);
trs = reshape(trs, 1, []); w = reshape(double(w), 1, []); files = cell(1, 2 * numel(trs));
if isempty(trs), w = zeros(1, 0); return, end
if any(~isfinite(w)) || any(w < 0) || abs(sum(w) - 1) > 1e-12
    error('buildScoringContext:realTracks', '%s: %s pool weights from index.csv must be >= 0 and normalise to 1.', lib, event);
end
for k = 1:numel(trs)
    tr = trs{k};
    if isfield(tr, 'meta'), tr = rmfield(tr, 'meta'); end
    tr.info = struct('slug', char(T.slug(k)), 'name', char(T.name(k)), 'tier', char(T.ensemble_tier(k)), ...
        'confidence', char(T.confidence(k)), 'poolWeight', w(k), 'csv', char(T.csv(k)), 'event', event);
    trs{k} = tr;
    f = char(fullfile(lib, T.csv(k))); files{2 * k - 1} = f; files{2 * k} = [f(1:end - 4) '.json'];
end
end

function [len, v] = refLaps(trs, veh, ggv)
% reference car: one QSS lap per course; timed length (lap_sim res.length) and average speed L / t
len = zeros(1, numel(trs)); v = len;
for k = 1:numel(trs)
    r = lap_sim(trs{k}, veh, ggv, 1);
    if ~isfinite(r.lap_time) || r.lap_time <= 0 || ~isfinite(r.length) || r.length <= 0
        nm = ''; if isfield(trs{k}, 'name'), nm = char(trs{k}.name); end
        error('buildScoringContext:refLap', 'Reference car: no valid lap on course %d (%s): t = %g s, L = %g m.', k, nm, r.lap_time, r.length);
    end
    len(k) = r.length; v(k) = r.length / r.lap_time;
end
end

function C = courseInfo(trs, nReal, T, pool, w, len, vRef, vWin, sVWin)
n = numel(trs); slug = cell(1, n); nm = slug; kind = slug; tier = slug;
for k = 1:n
    if k <= nReal
        slug{k} = char(T.slug(k)); nm{k} = char(T.name(k)); kind{k} = 'real'; tier{k} = char(T.ensemble_tier(k));
    else
        j = k - nReal; slug{k} = sprintf('stage1i_gen%d', j); nm{k} = sprintf('stage-1i generated course %d', j);
        kind{k} = 'generated'; tier{k} = 'gen';
    end
end
if abs(sum(w) - 1) > 1e-12, error('buildScoringContext:weights', 'course weights must sum to 1 (sum = %.15g).', sum(w)); end
C = struct('slug', {slug}, 'name', {nm}, 'kind', {kind}, 'tier', {tier}, 'poolWeight', pool, 'weight', w, ...
    'length_m', len, 'vRef_mps', vRef, 'vWin_mps', vWin, 'stretchVWin_mps', sVWin);
end

function C = genInfo(trs, w1)
% legacy: generated courses only, equal weights, no transfer
n = numel(trs); len = nan(1, n);
for k = 1:n, if isfield(trs{k}, 'length'), len(k) = trs{k}.length; end, end
slug = arrayfun(@(j) sprintf('stage1i_gen%d', j), 1:n, 'UniformOutput', false);
nm = arrayfun(@(j) sprintf('stage-1i generated course %d', j), 1:n, 'UniformOutput', false);
C = struct('slug', {slug}, 'name', {nm}, 'kind', {repmat({'generated'}, 1, n)}, 'tier', {repmat({'gen'}, 1, n)}, ...
    'poolWeight', zeros(1, n), 'weight', w1 * ones(1, n), 'length_m', len, 'vRef_mps', nan(1, n), 'vWin_mps', nan(1, n), ...
    'stretchVWin_mps', nan(1, n));
end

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

function [T, basis, rows] = readTminCsv(f)
% competition winning times: exactly one row per event (accel / skid / AX / endurance, common spellings)
if ~isfile(f)
    error('buildScoringContext:csv', 'Tmin file not found: %s (columns event,tmin_s,team,classified,time_basis,source,status,retrieved).', f);
end
C = readtable(f, 'FileType', 'text', 'Delimiter', ',', 'TextType', 'char', 'DatetimeType', 'text');
cols = {'event', 'tmin_s', 'team', 'classified', 'time_basis', 'source', 'status', 'retrieved'};
miss = setdiff(cols, C.Properties.VariableNames);
if ~isempty(miss), error('buildScoringContext:csv', '%s lacks column(s): %s', f, strjoin(miss, ', ')); end
alias = {{'accel', 'acceleration'}, {'skid', 'skidpad'}, {'ax', 'autocross'}, {'end', 'endurance', 'endu'}};
ev = lower(strtrim(cellstr(string(C.event))));
unk = setdiff(ev, [alias{:}]);
if ~isempty(unk), error('buildScoringContext:csv', '%s: unknown event(s): %s.', f, strjoin(unk, ', ')); end
T = nan(1, 4); basis = cell(1, 4);
rows = struct('event', {}, 'tmin_s', {}, 'team', {}, 'classified', {}, 'time_basis', {}, 'source', {}, 'status', {}, 'retrieved', {});
for e = 1:4
    hit = find(ismember(ev, alias{e}));
    if numel(hit) ~= 1, error('buildScoringContext:csv', '%s: expected exactly one row for event %s, found %d.', f, alias{e}{end}, numel(hit)); end
    t = C.tmin_s(hit); if iscell(t), t = str2double(t); end
    if ~isscalar(t) || ~isfinite(t) || t <= 0, error('buildScoringContext:csv', '%s: tmin_s of %s is not a positive time.', f, alias{e}{end}); end
    T(e) = t;
    b = lower(txt(C.time_basis(hit)));
    if contains(b, 'total'), basis{e} = 'total';
    elseif contains(b, 'lap') || contains(b, 'run') || contains(b, 'best'), basis{e} = 'lap';
    else, error('buildScoringContext:csv', '%s: time_basis "%s" of %s is not recognised (expect lap / run / best / total).', f, b, alias{e}{end});
    end
    if e <= 3 && strcmp(basis{e}, 'total'), error('buildScoringContext:csv', '%s: %s must be a single-run time.', f, alias{e}{end}); end
    r = struct();
    for k = 1:numel(cols), v = C.(cols{k})(hit); if strcmp(cols{k}, 'tmin_s'), r.(cols{k}) = t; else, r.(cols{k}) = txt(v); end, end
    rows(end + 1) = r; %#ok<AGROW>
end
end

function [P, rows] = readPmaxCsv(f)
% event maxima of the competition (event handbook): one row per event, dynamic + Efficiency required, statics kept
if ~isfile(f), error('buildScoringContext:pmax', 'Pmax file not found: %s (columns event,pmax,basis,source).', f); end
C = readtable(f, 'FileType', 'text', 'Delimiter', ',', 'TextType', 'char');
cols = {'event', 'pmax', 'basis', 'source'};
miss = setdiff(cols, C.Properties.VariableNames);
if ~isempty(miss), error('buildScoringContext:pmax', '%s lacks column(s): %s', f, strjoin(miss, ', ')); end
names = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance', 'Efficiency', 'BusinessPlan', 'CostManufacturing', 'EngineeringDesign'};
alias = {{'acceleration', 'accel'}, {'skidpad', 'skid'}, {'autocross', 'ax'}, {'endurance', 'end', 'endu'}, {'efficiency'}, ...
    {'businessplan', 'businessplanpresentation'}, {'costmanufacturing', 'costandmanufacturing', 'cost'}, {'engineeringdesign', 'design'}};
ev = lower(regexprep(cellstr(string(C.event)), '[^A-Za-z]', ''));
unk = setdiff(ev, [alias{:}]);
if ~isempty(unk), error('buildScoringContext:pmax', '%s: unknown event(s): %s.', f, strjoin(unk, ', ')); end
P = struct(); P.static = struct();
rows = struct('event', {}, 'pmax', {}, 'basis', {}, 'source', {});
for e = 1:numel(names)
    hit = find(ismember(ev, alias{e}));
    if numel(hit) > 1, error('buildScoringContext:pmax', '%s: %d rows for %s.', f, numel(hit), names{e}); end
    if isempty(hit)
        if e <= 5, error('buildScoringContext:pmax', '%s: no row for %s (required).', f, names{e}); end
        continue
    end
    v = C.pmax(hit); if iscell(v), v = str2double(v); end
    if ~isscalar(v) || ~isfinite(v) || v <= 0, error('buildScoringContext:pmax', '%s: pmax of %s is not a positive number.', f, names{e}); end
    if e <= 5, P.(names{e}) = v; else, P.static.(names{e}) = v; end
    rows(end + 1) = struct('event', names{e}, 'pmax', v, 'basis', txt(C.basis(hit)), 'source', txt(C.source(hit))); %#ok<AGROW>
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
