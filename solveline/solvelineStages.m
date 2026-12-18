function R = solvelineStages(which)
%SOLVELINESTAGES The stage registry of MRSolve: which stages each solveline runs, in which order.
%
%   names = solvelineStages()          1 x 4 cellstr {'derive' 'evaluate' 'export' 'visualize'}
%   rows  = solvelineStages('derive')  1 x N struct array of stage rows, in run order
%
% A solveline is a composition of shared stages (plan v2, "Architecture: one core, four flows"). Each stage is one
% function  out = stageX(spec, in, rc)  with a gate; runSolveline runs the rows in order and writes run.json.
%
% ROW FIELDS
%   .name       stage id (valid MATLAB field name, unique across solvelines: the cache folder and the key of out)
%   .label      plan name of the stage
%   .planNo     plan v2 stage number: '0' '1' '2' '3' '4' '5' '6' '7' '7b' '8' '9' 'E' 'X' 'V'
%   .fn         stage function name ('' = not implemented yet: runSolveline errors MRSolve:notImplemented)
%   .step       refactor step that implements it. Step 4 implements 'score' only. The numbers of the later steps are
%               PROVISIONAL (set here, in one place) until the coordinator fixes the step plan. Step 5 adds
%               'monteCarlo' (stageMonteCarlo: CFD factor, CdA, driver skill; the tyre box joins it later) and
%               'sensitivities' (stageSensitivities); Step 6 adds 'layoutMass' (stageLayoutMass, evaluate mode first).
%
% Shared stages (spec, car, context) appear in several solvelines with the same name, so they share one cache.
% A custom registry (tests, experiments) is any function with this same two-call protocol, passed to runSolveline /
% submitJob as opts.registry = '<function name>'.
%
% Core order (plan item 30): spec, car, context, layout + mass, corners, revisions, setup, package, loads + sizing,
% score, pick; evaluate: rules, clearance, structure, Monte Carlo, sensitivities; export; visualize.
names = {'derive', 'evaluate', 'export', 'visualize'};
if nargin < 1
    R = names; return
end
if ~(ischar(which) || (isstring(which) && isscalar(which)))
    error('MRSolve:solveline', 'solvelineStages: the solveline name must be text (%s).', strjoin(names, ' | '));
end
which = char(which);

%        name            label                               planNo  fn            step
core = {'spec',          'Spec (validate, hash)',            '0',    '',           5
        'car',           'Car (buildCar)',                   '1',    '',           5
        'context',       'Context (FS 2027 ctx)',            '2',    '',           5};
switch which
    case 'derive'
        T = [core
            {'layoutMass',    'Layout + mass',                    '3',    'stageLayoutMass', 6
             'corners',       'Corners (ranked F/R solve)',       '4',    'stageCorners', 7
             'revisions',     'Revisions (child runs)',           '5',    '',           8
             'setup',         'Setup (springs, bars)',            '6',    '',           9
             'package',       'Package (stations, frame rules)',  '7',    '',           10
             'loadsSizing',   'Loads + sizing (static, fatigue)', '7b',   '',           11
             'score',         'Score (fsScoreCar)',               '8',    'stageScore', 4
             'pick',          'Pick (best pair beyond 2 sigma)',  '9',    '',           12}];
    case 'evaluate'
        T = [core
            {'rules',         'FS 2027 rules',                    'E',    '',           13
             'clearance',     'Clearance report',                 'E',    '',           13
             'structure',     'Structure (designBasis checks)',   'E',    '',           13
             'monteCarlo',    'Monte Carlo (uncertainty -> P10/P50/P90)', 'E', 'stageMonteCarlo', 5
             'sensitivities', 'Sensitivities dP/dx',              'E',    'stageSensitivities', 5
             'aeroPackage',   'Aero package (map family, scored configurations)', 'E', 'stageAeroPackage', 16
             'intakeExhaust', 'Intake + exhaust intent (capsules vs frame, rules)', 'E', 'stageIntakeExhaust', 16}];
    case 'export'
        T = [core(1:2, :)
            {'export',        'Export (CSV, SW equations)',       'X',    '',           14}];
    case 'visualize'
        T = {'visualize',     'Visualize (run records only)',     'V',    '',           15};
    otherwise
        error('MRSolve:solveline', 'Unknown solveline ''%s''. Solvelines: %s.', which, strjoin(names, ' | '));
end
R = cell2struct(T, {'name', 'label', 'planNo', 'fn', 'step'}, 2)';
end
