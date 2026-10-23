function transientCompile(car)
%TRANSIENTCOMPILE Build transientStep_mex with MATLAB Coder for a ~20-50x
% faster transient solver. Run once per machine (or after editing
% transientDerivs.m / tireForces.m / lut1m.m). The MEX is written next to
% this file; transientLapSim.m uses it automatically when it matches the
% model struct, and falls back to plain MATLAB otherwise.
%   transientCompile            builds for the default car
%   transientCompile(car)
if nargin < 1 || isempty(car), car = carDefault(); end
car = carDerive(car);
veh = build_vehicle(car);
M = transientBuildModel(car, veh);
here = fileparts(mfilename('fullpath'));
cfg = coder.config('mex');
cfg.GenerateReport = false;
cfg.IntegrityChecks = false;
cfg.ResponsivenessChecks = false;
args = {zeros(M.nStates, 1), zeros(1, 7), coder.typeof(M), 0.002};
fprintf('Building transientStep_mex (MATLAB Coder)...\n');
codegen('transientStep', '-config', cfg, '-args', args, '-d', fullfile(tempdir, 'transient_codegen'), '-o', fullfile(here, 'transientStep_mex'));
clear transientStep_mex
if transientMexOk(M), fprintf('OK: transientStep_mex built and verified against the MATLAB version.\n');
else, warning('transientCompile:verify', 'MEX built but did not verify against the MATLAB version.'); end
end
