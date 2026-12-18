function R = dashStages(which)
%DASHSTAGES Test registry for the two shadow stages (18 Nov 2026): runSolveline(spec, 'intent', struct('registry', 'dashStages', ...)).
% Same two-call protocol as solvelineStages. At merge the two rows go into solvelineStages (MERGE_NOTES.md).
if nargin < 1, R = {'intent'}; return, end
T = {'aeroPackage',   'Aero package (map family, scored configurations)', 'E', 'stageAeroPackage',   16
     'intakeExhaust', 'Intake + exhaust intent (capsules vs frame, rules)', 'E', 'stageIntakeExhaust', 16};
R = cell2struct(T, {'name', 'label', 'planNo', 'fn', 'step'}, 2)';
end
