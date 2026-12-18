% nvInstall2.m - SCRIPT (runs/_dev/novel, 20 Nov 2026): shadow of lapsim/solve_ax_limits.m (the QSS longitudinal kernel)
% with guarded hooks read from veh.car.novel. Needs R0 and NV (nvInstall.m first). No tracked file is touched: the
% tracked text is copied into this folder with the lines below replaced; without car.novel the result is unchanged.
%   car.novel.brakeBiasIdeal   true: both axles reach their limit together at every (V, ax, ay) = the upper bound of any
%                              brake-bias migration: F_tyre <= min(budF, hwF) + min(budR, hwR)   (Limpert, Brake Design
%                              and Safety ch. 7: ideal brake-force distribution; Milliken RCVD sec 20.5)
%   car.novel.brakeBiasVsDecel 2 x n [decel m/s^2; front bias]: bias scheduled on deceleration (what a pressure-
%                              sensitive proportioning element can do), linear, clamped at the ends
%   car.novel.drs              struct .aero (the aero struct of the flap-open car), .frac (0..1 share of the
%                              closed -> open change realised), .ayMax_mps2 (open only below this lateral acceleration).
%                              ACCELERATION branch only: feasible = closed OR open, i.e. the flap is open only where
%                              that gives more forward acceleration; braking and cornering always see the closed car.
nvT = fileread(fullfile(R0, 'lapsim', 'solve_ax_limits.m'));
nvP = { ...
 'bias = veh.brake_bias_front;', ['bias = veh.brake_bias_front;' newline 'nvN = getfield_or(getfield_or(veh, ''car'', struct()), ''novel'', struct()); nvBiasIdeal = isfield(nvN, ''brakeBiasIdeal'') && nvN.brakeBiasIdeal; nvBiasTab = getfield_or(nvN, ''brakeBiasVsDecel'', []); nvDrs = getfield_or(nvN, ''drs'', []); nvVehO = veh;' newline 'if ~isempty(nvDrs), nvVehO.aero = nvDrs.aero; end']; ...
 'function [c, Fres] = axleCaps(ax)', ['function [c, Fres] = axleCaps(ax, nvOpen)' newline 'if nargin < 2, nvOpen = false; end']; ...
 '[Fdn, Fdr, ~, copA] = aero_converged(veh, V, ax);', ['[Fdn, Fdr, ~, copA] = aero_converged(veh, V, ax);' newline 'if nvOpen, [nvFdn, nvFdr, ~, nvCop] = aero_converged(nvVehO, V, ax); nvF = nvDrs.frac; nvFront = (1 - nvF) .* Fdn .* copA + nvF .* nvFdn .* nvCop; Fdn = (1 - nvF) .* Fdn + nvF .* nvFdn; Fdr = (1 - nvF) .* Fdr + nvF .* nvFdr; copA = nvFront ./ max(Fdn, eps); end']; ...
 'function ok = accelOK(ax)', ['function ok = accelOK(ax)' newline 'ok = accelOK0(ax, false); if ~isempty(nvDrs), ok = ok | ((ay <= nvDrs.ayMax_mps2) & accelOK0(ax, true)); end' newline 'end' newline 'function ok = accelOK0(ax, nvOpen)']; ...
 '[c, Fres] = axleCaps(ax);', '[c, Fres] = axleCaps(ax, nvOpen);'; ...
 'needF = bias .* Ftyre;  needR = (1 - bias) .* Ftyre;', ['nvB = bias; if ~isempty(nvBiasTab), nvB = interp1(nvBiasTab(1, :), nvBiasTab(2, :), min(max(b, nvBiasTab(1, 1)), nvBiasTab(1, end))); end' newline 'needF = nvB .* Ftyre;  needR = (1 - nvB) .* Ftyre;']; ...
 'ok = c.latOK & (needF <= min(budF, hwF)) & (needR <= min(budR, hwR));', ['ok = c.latOK & (needF <= min(budF, hwF)) & (needR <= min(budR, hwR));' newline 'if nvBiasIdeal, ok = c.latOK & (Ftyre <= min(budF, hwF) + min(budR, hwR)); end']};
for nvK = 1:size(nvP, 1)
    if numel(strfind(nvT, nvP{nvK, 1})) ~= 1, error('nvInstall2:pattern', 'solve_ax_limits.m changed: pattern %d not found exactly once.', nvK); end
    nvT = strrep(nvT, nvP{nvK, 1}, nvP{nvK, 2});
end
nvFid = fopen(fullfile(NV, 'solve_ax_limits.m'), 'w'); fwrite(nvFid, nvT); fclose(nvFid);
addpath(NV, '-begin'); rehash; clear solve_ax_limits
fprintf('nvInstall2: %s\n', which('solve_ax_limits'));
clear nvT nvP nvK nvFid
