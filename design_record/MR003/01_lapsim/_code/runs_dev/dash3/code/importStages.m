function R = importStages(which)
%IMPORTSTAGES Stage registry of the 'import' solvelines (20 Nov 2026): stages that READ finished results into ONE run
% record, so the dashboard (which only reads run records) can show a car whose results were made outside runSolveline.
% Nothing in these solvelines solves, sizes or scores.
%
%   names = importStages()             {'import', 'import2'}
%   rows  = importStages('import')     stage rows, same fields as solvelineStages
%   rows  = importStages('import2')    'import' with the car record of MR003A as 'layoutMass' (stageImportCarMass), the
%                                      score taken whole from a trace file (stageImportScoreMat), plus the scorer's laps
%                                      with telemetry (lapTraces) and the design records
%   run   = runSolveline(struct('id', 'MR003A'), 'import2', struct('registry', 'importStages', 'stageOpts', ...))
%
% Two rows carry the NAME of a derive stage ('layoutMass', 'score') because the Mass & layout and the Lap & events pages
% read those stage names; their functions re-publish a finished result and say so in their gate message, summary and
% output (.importedFrom). The other rows are the same stage functions the 'evaluate' solveline registers.
if nargin < 1, R = {'import', 'import2', 'import3'}; return, end
T = {'layoutMass',     'Layout + mass (IMPORT: output of a finished layout run, re-published)', '3',  'stageImportLayoutMass', 16
     'score',          'Score (IMPORT: text record of a finished scorer run)',                   '8',  'stageImportScore',      16
     'aeroPackage',    'Aero package (map family, scored configurations)',                       'E',  'stageAeroPackage',      16
     'intakeExhaust',  'Intake + exhaust intent (capsules vs frame, rules)',                     'E',  'stageIntakeExhaust',    16
     'frameStructure', 'Frame structure record (IMPORT: members, load cases, tabs, mounts)',     'E',  'stageFrameStructure',   16
     'cornersPack',    'Corners pack record (IMPORT: hardpoints, actuation, clearances)',        'E',  'stageCornersPack',      16
     'cadPackage',     'CAD package manifest (IMPORT: files, flags)',                            'X',  'stageCadPackage',       16};
switch char(which)
    case 'import'
    case 'import2'
        T(1, :) = {'layoutMass', 'Layout + mass (IMPORT: the MR003A car record - scored car, r6.3b frame, stated masses, gaps)', '3', 'stageImportCarMass', 16};
        T(2, :) = {'score', 'Score (IMPORT: the whole fsScoreCar result of a re-scored car, from its trace file)', '8', 'stageImportScoreMat', 16};
        T = [T; {'lapTraces',     'Lap traces (IMPORT: the scorer''s laps with telemetry)',          '8',  'stageLapTraces',        16
                 'designRecords', 'Design records (IMPORT: notes and lists, word for word)',         'X',  'stageDesignRecords',    16}];
    case 'import3'   % SHADOW runs/_dev/dash3 (22 Nov 2026): import2 + the Monte Carlo of the scored car (stageImportMonteCarlo)
        T(1, :) = {'layoutMass', 'Layout + mass (IMPORT: the MR003 car record - scored car, r6.3e frame, stated masses, gaps)', '3', 'stageImportCarMass', 16};
        T(2, :) = {'score', 'Score (IMPORT: the whole fsScoreCar result of a re-scored car, from its trace file)', '8', 'stageImportScoreMat', 16};
        T = [T; {'lapTraces',     'Lap traces (IMPORT: the scorer''s laps with telemetry)',          '8',  'stageLapTraces',        16
                 'designRecords', 'Design records (IMPORT: notes and lists, word for word)',         'X',  'stageDesignRecords',    16
                 'monteCarlo',    'Monte Carlo (IMPORT: a finished MC of the scored car, mc_mr003_*.mat)', '9', 'stageImportMonteCarlo', 16}];
    otherwise
        error('MRSolve:solveline', 'importStages has the solvelines ''import'', ''import2'' and ''import3'' (asked: %s).', char(which));
end
R = cell2struct(T, {'name', 'label', 'planNo', 'fn', 'step'}, 2)';
end
