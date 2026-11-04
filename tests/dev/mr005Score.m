function [P, T, A, per] = mr005Score(car)
%MR005SCORE (4 Nov 2026) The one MR005 scorer, identical for every car of the benchmark: FS 2027 D 9.1.1 dynamic points,
% full aero, the MR003 stage-1i 6-course ensemble context and calibration speed, Tmin from the FSG 2026 results
% (reports/MR003/stage1i_surface.mat, stage1j.mat), rigid links, the 14400 rpm scoring redline, no launch / traction
% control (= dev_mr004_stage3's rigLim). P = mean of the per-config points (one config: full).
persistent ctx Vc Tmin
if isempty(ctx)
    root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003');
    L = load(fullfile(o3, 'stage1i_surface.mat'), 'ctx', 'Vc'); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
end
car.structure.compliance.model = 'rigid'; car.powertrain.engine.redline_rpm = 14400;
if isfield(car.powertrain, 'control'), car.powertrain = rmfield(car.powertrain, 'control'); end
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
[P, T, A, per] = mr003FsDirect(car, 'full', ctx, Vc, Tmin); P = mean(P);
end
