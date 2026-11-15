function tests = test_viz_readonly
%TEST_VIZ_READONLY Rule V of the Visualize solveline: app/, viz/ and statics/ never solve, score or read files
% except through app/RunStore.m (DESIGN.md section 8; milestone M0, 15 Nov 2026). solveline/views/ (the stage view
% payloads) is held to the same rule: a view reshapes a stage output, it never solves or reads files.
% Static scan (comments stripped). Until milestone M7 the legacy app/MRSolveLegacyApp.m is reported, not failed.
tests = functiontests(localfunctions);
end

function testNoSolverOrScorerCalls(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
deny = {'carDerive', 'build_vehicle', 'build_ggv', 'runEvent', 'runAllEvents', 'lap_sim', 'solveCornerPose', ...
    'solveBellcrank', 'runLateralGSweep', 'runCornerSweep', 'computeAckermannSweep', 'transientLapSim', 'maneuverSim', ...
    'maneuverStepSteer', 'maneuverSlalom', 'maneuverTrailBrake', 'stabilitySuite', 'yawMomentDiagram', 'fsScoreCar', ...
    'fsScore2027', 'fsEfficiency2027', 'points_acceleration', 'points_skidpad', 'points_autocross', 'points_endurance', ...
    'fsae_total_score', 'time_score_linear', 'time_score_quadratic', 'frameTorsionFE', 'frameFE', 'massProperties', ...
    'aero_converged', 'aero_forces', 'wheel_force_at_speed', 'tireForces', 'tire_peak_forces', 'suspensionStructure', ...
    'checkRules', 'checkFrameRules', 'weldabilityCheck', 'packagingEnvelopes', 'unsprungModel', 'kerbStrikeLoads', ...
    'frameFatigueSpectrum', 'monteCarloTracks', 'carSensitivity', 'carSweep2D', 'carGlobalSensitivity', 'marginalReturns'};
denyPrefix = {'optimize'};                                           % optimizeX
sd = dir(fullfile(root, 'solveline', 'stages', '*.m'));                % the solveline stage functions (stageScore, ...)
deny = [deny, regexprep({sd.name}, '\.m$', '')];
% LEGACY viz functions that still compute (written for the legacy app, before run records): each moves to a precomputed
% stage view in its dashboard milestone (DESIGN.md section 7) and leaves this list. The list may only shrink: a NEW file
% that solves fails the test; a listed file that no longer solves is reported so it can be taken off.
legacyViz = {'viz/animateCarSweep.m', 'viz/app/vizAeroBalance.m', 'viz/app/vizCarScene.m', 'viz/app/vizCornerScene.m', ...
    'viz/app/vizGGVSurface.m', 'viz/app/vizMassLayout.m', 'viz/app/vizPackaging.m', 'viz/app/vizPowertrain.m', ...
    'viz/app/vizRanking.m', 'viz/app/vizRuleMargins.m', 'viz/app/vizSteerSweep.m', 'viz/app/vizTires.m', ...
    'viz/app/vizWeldFlags.m', 'viz/cad/animateEvent.m', 'viz/cad/cadKinematicSweep.m', 'viz/cad/cadModel.m', ...
    'viz/cad/poseCar.m'};
files = [listM(fullfile(root, 'app')); listM(fullfile(root, 'viz')); listM(fullfile(root, 'statics')); ...
    listM(fullfile(root, 'solveline', 'views'))];
legacy = fullfile(root, 'app', 'MRSolveLegacyApp.m');
bad = {}; legacyHits = {}; done = true(size(legacyViz));
for k = 1:numel(files)
    src = stripComments(fileread(files{k}));
    hits = deny(cellfun(@(n) ~isempty(regexp(src, ['(?<![\w.])' n '\s*\('], 'once')), deny));
    for p = denyPrefix
        m = regexp(src, ['(?<![\w.])(' p{1} '[A-Z]\w*)\s*\('], 'tokens');
        hits = [hits, cellfun(@(t) t{1}, m, 'UniformOutput', false)]; %#ok<AGROW>
    end
    if ~contains(files{k}, 'RunStore.m')
        io = regexp(src, '(?<![\w.])(load|readtable|save|writetable|fopen)\s*\(', 'tokens');
        hits = [hits, cellfun(@(t) t{1}, io, 'UniformOutput', false)]; %#ok<AGROW>
    end
    hits = unique(hits);
    if isempty(hits), continue, end
    rel = strrep(strrep(files{k}, [root filesep], ''), filesep, '/');
    msg = sprintf('%s: %s', rel, strjoin(hits, ', '));
    if strcmp(files{k}, legacy) || any(strcmp(rel, legacyViz)), legacyHits{end + 1} = msg; else, bad{end + 1} = msg; end %#ok<AGROW>
    done(strcmp(legacyViz, rel)) = false;
end
if ~isempty(legacyHits), fprintf('test_viz_readonly (legacy, migrating by milestone): %s\n', strjoin(legacyHits, ' | ')); end
gone = legacyViz(done & cellfun(@(f) isfile(fullfile(root, f)), legacyViz));
if ~isempty(gone), fprintf('test_viz_readonly: no longer computes, take off legacyViz: %s\n', strjoin(gone, ', ')); end
verifyEmpty(testCase, bad, strjoin(bad, newline));
end

function F = listM(folder)
F = {};
if ~isfolder(folder), return, end
d = dir(fullfile(folder, '**', '*.m'));
F = fullfile({d.folder}', {d.name}');
end

function s = stripComments(s)
% drop block comments and % comments outside single-quoted strings (good enough for a lint; not a parser)
s = regexprep(s, '%\{.*?%\}', '');
lines = strsplit(s, newline);
for k = 1:numel(lines)
    L = lines{k}; inStr = ''; tr = ['A':'Z' 'a':'z' '0':'9' ')]}_.'''];   % chars after which ' is a transpose
    for j = 1:numel(L)
        ch = L(j);
        if ~isempty(inStr)
            if ch == inStr, inStr = ''; end                              % closing quote ('' / "" re-opens next char)
        elseif ch == '"'
            inStr = '"';
        elseif ch == '''' && (j == 1 || ~any(L(j - 1) == tr))
            inStr = '''';
        elseif ch == '%'
            L = L(1:j - 1); break
        end
    end
    lines{k} = L;
end
s = strjoin(lines, newline);
end
