function [TminAX, TminEND, info] = fsTminTransfer(vAnchor_mps, axSpeedRatio, ax, en)
%FSTMINTRANSFER Course-specific Autocross / Endurance Tmin from a competition winner's Endurance pace, carried onto any
% scoring course through a reference car's QSS average speed (the "reference-car speed transfer" of MRSolve Step 1b).
%
%   [TminAX, TminEND, info] = fsTminTransfer(vAnchor_mps, axSpeedRatio, ax, en)
%
% FORMULAS (X = one scoring course; pool = the REAL Endurance courses, weights poolWeight)
%   vRefPool     = sum_i poolWeight_i * vRef(X_i)                     reference car, weighted over the real END pool
%   vWin,END(X)  = vAnchor * vRef(X) / vRefPool                       winner's Endurance pace on course X
%   vWin,AX(X)   = vAnchor * axSpeedRatio * vRef(X) / vRefPool        winner's Autocross pace on course X
%   Tmin(X)      = L(X) / vWin(X)                                     s, on the same basis as the scored lap / run
% so sum_i poolWeight_i * vWin,END(X_i) = vAnchor exactly: on the real pool the winner averages its measured pace, and
% each course is faster or slower than that in proportion to how the reference car finds it.
% ASSUMPTION: the winner's speed scales from course to course like the reference car's (same ratio). The reference car
% enters only through ratios vRef(X) / vRefPool, so its absolute pace (and an overall grip calibration) cancels.
%
% INPUTS (all explicit; this function reads no file and runs no simulation)
%   vAnchor_mps   scalar m/s, the winner's Endurance average speed (FS D 7.1 distance / classified Endurance time)
%   axSpeedRatio  scalar, winner's Autocross / Endurance average-speed ratio on the SAME layout (evidence: FSG 2026 0.99)
%   ax            struct: .length_m (1 x nA m, timed course length), .vRef_mps (1 x nA m/s, reference car L / t)
%   en            struct: .length_m, .vRef_mps (1 x nE), .poolWeight (1 x nE, >= 0, sum 1; 0 = not in the real pool)
% OUTPUTS
%   TminAX 1 x nA s, TminEND 1 x nE s
%   info   .vRefPool_mps, .vWinAX_mps (1 x nA), .vWinEND_mps (1 x nE), .vWinPoolEND_mps (= vAnchor, check), .formula
if nargin < 4, error('fsTminTransfer:args', 'fsTminTransfer(vAnchor_mps, axSpeedRatio, ax, en): four inputs are required.'); end
posScalar(vAnchor_mps, 'vAnchor_mps'); posScalar(axSpeedRatio, 'axSpeedRatio');
ax = courseSet(ax, 'ax', false); en = courseSet(en, 'en', true);
w = en.poolWeight;
if any(w < 0) || abs(sum(w) - 1) > 1e-12
    error('fsTminTransfer:poolWeight', 'en.poolWeight must be >= 0 and sum to 1 (sum = %.15g).', sum(w));
end
vRefPool = sum(w .* en.vRef_mps);
vWinEND = vAnchor_mps * en.vRef_mps / vRefPool;
vWinAX = vAnchor_mps * axSpeedRatio * ax.vRef_mps / vRefPool;
TminEND = en.length_m ./ vWinEND;
TminAX = ax.length_m ./ vWinAX;
info = struct('vRefPool_mps', vRefPool, 'vWinAX_mps', vWinAX, 'vWinEND_mps', vWinEND, ...
    'vWinPoolEND_mps', sum(w .* vWinEND), 'vAnchor_mps', vAnchor_mps, 'axSpeedRatio', axSpeedRatio, ...
    'formula', 'Tmin(X) = L(X) / vWin(X); vWin,END(X) = vAnchor vRef(X)/vRefPool; vWin,AX(X) = vAnchor rAX vRef(X)/vRefPool; vRefPool = sum w_i vRef(X_i) over the real Endurance pool');
end

function posScalar(x, nm)
if ~isnumeric(x) || ~isscalar(x) || ~isfinite(x) || x <= 0
    error('fsTminTransfer:args', '%s must be a positive finite scalar.', nm);
end
end

function s = courseSet(s, nm, needW)
need = {'length_m', 'vRef_mps'}; if needW, need{end + 1} = 'poolWeight'; end
if ~isstruct(s) || ~all(isfield(s, need)), error('fsTminTransfer:args', '%s must be a struct with fields %s.', nm, strjoin(need, ', ')); end
n = numel(s.length_m);
for k = 1:numel(need)
    v = s.(need{k});
    if ~isnumeric(v) || numel(v) ~= n || n == 0 || any(~isfinite(v(:)))
        error('fsTminTransfer:args', '%s.%s must be %d finite values (same count as %s.length_m, at least one).', nm, need{k}, n, nm);
    end
    s.(need{k}) = reshape(double(v), 1, []);
end
if any(s.length_m <= 0) || any(s.vRef_mps <= 0)
    error('fsTminTransfer:args', '%s.length_m and %s.vRef_mps must be positive.', nm, nm);
end
end
