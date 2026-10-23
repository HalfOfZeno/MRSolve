function [forceFcn, ok, msg] = loadDamperDynoCurve(csvPath)
%LOADDAMPERDYNOCURVE Load a REAL digitized Ohlins TTX25 MkII dyno curve
%   from a CSV file, if and when the team obtains one (e.g. Ohlins' own
%   dyno-software raw export, or a hand-digitized trace of the PDF chart
%   via a tool like WebPlotDigitizer) - see metrics/computeDamperForce.m's
%   header for why the CURRENT default model is a hand-calibrated
%   approximation of a single chart data point, not real digitized data.
%
%   Mirrors the pattern already used in the separate FSAE_LTS project for
%   the same class of problem (engine/dyno_torque_restricted.m's
%   ep.dyno_restricted_csv_path hook) - an optional real-data override that
%   is silently absent until the team supplies the file, never a hard
%   dependency, and never a crash when the path is simply unset.
%
%   Expected CSV schema (header row required, columns in any order):
%     velocity_mmps        - damper-rod velocity, mm/s, POSITIVE values
%                             only (compression and rebound are separate
%                             columns below, not separate rows with a
%                             signed velocity)
%     force_compression_N  - force (N) at that |velocity| in compression
%     force_rebound_N      - force (N, positive magnitude) at that
%                             |velocity| in rebound
%   One row per tested speed point - however many the real dyno sweep has;
%   this function does not assume a fixed count or a fixed knee velocity,
%   unlike the bilinear approximation it replaces. Multiple adjuster
%   settings are NOT supported in this first version (one curve per file,
%   matching whatever single adjuster setting the digitized data was
%   recorded at) - a future version could add lsClicks/hsTurns columns and
%   interpolate across settings too, the same way computeDamperForce.m's
%   bilinear model currently scales for adjuster position; that is not
%   built here because no real multi-setting digitized data exists yet to
%   validate it against (this is exactly the kind of "logic for data you
%   don't have" this function itself already is - a second layer of the
%   same problem is left for when the first layer has real data to prove
%   itself against).
%
%   Returns:
%     forceFcn - a function handle F = forceFcn(vDamperMmPerS) matching
%                computeDamperForce.m's own signed convention (+ =
%                compression, - = rebound), built via linear interpolation
%                (extrapolated flat-continuation beyond the data's own
%                tested range via 'extrap', since a damper's force-velocity
%                curve is not reliably linear to extrapolate further, and
%                this is the same fallback choice 'extrap' already makes
%                elsewhere in this project, e.g. computeAckermannSweep.m).
%     ok       - true if the file was found and parsed successfully.
%     msg      - human-readable status/error string (empty if ok).
forceFcn = [];
ok = false;
msg = '';
if nargin < 1 || isempty(csvPath)
    msg = 'No CSV path supplied.';
    return;
end
if ~isfile(csvPath)
    msg = sprintf('Damper dyno CSV not found: %s', csvPath);
    return;
end
try
    T = readtable(csvPath);
catch err
    msg = sprintf('Could not read %s as a table: %s', csvPath, err.message);
    return;
end
required = {'velocity_mmps', 'force_compression_N', 'force_rebound_N'};
missingCols = setdiff(required, T.Properties.VariableNames);
if ~isempty(missingCols)
    msg = sprintf('%s is missing required column(s): %s', csvPath, strjoin(missingCols, ', '));
    return;
end
v = T.velocity_mmps(:);
fComp = T.force_compression_N(:);
fReb = T.force_rebound_N(:);
if any(v < 0)
    msg = 'velocity_mmps must be >= 0 (compression/rebound are separate columns, not a signed velocity) - see this function''s header.';
    return;
end
[v, sortIdx] = sort(v);
fComp = fComp(sortIdx);
fReb = fReb(sortIdx);
if numel(unique(v)) < numel(v)
    msg = 'velocity_mmps contains duplicate values - cannot build a unique interpolant.';
    return;
end
if numel(v) < 2
    msg = 'Need at least 2 distinct velocity points to interpolate.';
    return;
end
forceFcn = @(vq) evalDamperCurve(vq, v, fComp, fReb);
ok = true;
end

function F = evalDamperCurve(vDamperMmPerS, v, fComp, fReb)
F = zeros(size(vDamperMmPerS));
isComp = vDamperMmPerS >= 0;
av = abs(vDamperMmPerS);
F(isComp)  =  interp1(v, fComp, av(isComp),  'linear', 'extrap');
F(~isComp) = -interp1(v, fReb,  av(~isComp), 'linear', 'extrap');
end
