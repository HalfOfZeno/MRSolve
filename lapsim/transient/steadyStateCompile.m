function steadyStateCompile(car)
%STEADYSTATECOMPILE Build steadyStateCore_mex with MATLAB Coder (16 Nov 2026, speed-up B): the whole steady-state turn
% solve in C. Run once per machine, or after editing steadyStateCore / transientDerivs / tireForces / lut1m. Same model
% struct type as transientCompile (road tables, state vector and the Ackermann table variable-size).
%   steadyStateCompile            builds for MR002G
%   steadyStateCompile(car)
if nargin < 1 || isempty(car), car = buildCar('MR002G'); end
car = carDerive(car, 'standard');
M = transientBuildModel(car, build_vehicle(car));
if isfield(M, 'mmmDiff'), M = rmfield(M, 'mmmDiff'); end
M.CDA = 0; M.Crr = 0;
here = fileparts(mfilename('fullpath'));
cfg = coder.config('mex'); cfg.GenerateReport = false; cfg.IntegrityChecks = false; cfg.ResponsivenessChecks = false;
T = coder.typeof(M);
for f = {'roadZL', 'roadZR', 'roadSL', 'roadSR'}, T.Fields.(f{1}) = coder.typeof(0, [1 Inf], [0 1]); end
T.Fields.ackTab = coder.typeof(0, [Inf 2], [1 0]);
args = {T, 0, 0, zeros(1, 7), zeros(4, 1)};
fprintf('Building steadyStateCore_mex (MATLAB Coder)...\n');
codegen('steadyStateCore', '-config', cfg, '-args', args, '-d', fullfile(tempdir, 'ssc_codegen'), '-o', fullfile(here, 'steadyStateCore_mex'));
clear steadyStateCore_mex
end
