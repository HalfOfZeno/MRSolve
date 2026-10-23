function report = singularityReport(sweepFlags, thetaLvec)
%SINGULARITYREPORT Summarise convergence / over-articulation flags across a
%   sweep and print a short report to the command window.
%   NOTE: this prints to stdout (fprintf(1,...)), not stderr - an earlier
%   version used fprintf(2,...), which is technically correct (it is
%   diagnostic output) but made MATLAB-automation tooling that treats any
%   stderr text as a failure report a perfectly successful run as an
%   error. Flagged steps are an EXPECTED, informative part of a normal run
%   (they mark real over-articulation limits), not a script failure.
nBad = 0;
lines = {};
for i = 1:numel(sweepFlags)
    if ~sweepFlags(i).converged
        nBad = nBad + 1;
        lines{end+1} = sprintf('  thetaL=%.2f deg (step %d): %s', thetaLvec(i), i, strjoin(sweepFlags(i).warnings, '; ')); %#ok<AGROW>
    end
end
report = struct();
report.numFlaggedSteps = nBad;
report.totalSteps = numel(sweepFlags);
report.details = lines;
if nBad > 0
    fprintf('[SINGULARITY CHECK] %d / %d sweep steps flagged (over-articulation or non-convergence):\n', nBad, numel(sweepFlags));
    fprintf('%s\n', strjoin(lines, newline));
else
    fprintf('[SINGULARITY CHECK] All %d sweep steps converged cleanly.\n', numel(sweepFlags));
end
end
