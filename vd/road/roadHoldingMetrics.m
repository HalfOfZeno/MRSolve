function R = roadHoldingMetrics(res, tSettle)
%ROADHOLDINGMETRICS Per-corner road-holding statistics from a transient run
% (8 Nov 2026): RMS(Fz,dyn / Fz,stat), wheel lift and the load range.
%
% CONTRACT
%   R = roadHoldingMetrics(res)               R = roadHoldingMetrics(res, tSettle)
%   res     : maneuverSim / transientLapSim(...).transient output with .t (1 x n) and .Fz (4 x n, FL FR RL RR) [N]
%   tSettle : ignore t < tSettle [s] (start-up transient), default 0.5
%   R.ratio (1 x 4)  RMS(Fz - mean Fz) / mean Fz over the window (Heissing & Ersoy 2011 sec 2.4.7.2 eq 2.202 /
%                    sec 2.6.1); the window mean is the static + aero load on a straight constant-speed run
%   R.meanFz_N, R.minFz_N, R.maxFz_N (1 x 4), R.liftFraction (1 x 4: share of samples with Fz <= 1 N),
%   R.front / R.rear (load-weighted axle ratios), R.window_s ([t0 t1])
%   Errors when the window has fewer than 50 samples.
if nargin < 2 || isempty(tSettle), tSettle = 0.5; end
if ~isfield(res, 't') || ~isfield(res, 'Fz') || size(res.Fz, 1) ~= 4, error('roadHoldingMetrics:input', 'res needs t (1 x n) and Fz (4 x n).'); end
sel = res.t >= tSettle & all(isfinite(res.Fz), 1);
if nnz(sel) < 50, error('roadHoldingMetrics:short', 'Only %d samples after tSettle = %g s.', nnz(sel), tSettle); end
F = res.Fz(:, sel);
mu_ = mean(F, 2).';
R.meanFz_N = mu_;
R.ratio = sqrt(mean((F - mu_.').^2, 2)).' ./ max(mu_, eps);
R.minFz_N = min(F, [], 2).'; R.maxFz_N = max(F, [], 2).';
R.liftFraction = mean(F <= 1, 2).';
R.front = sum(R.ratio(1:2) .* mu_(1:2)) / sum(mu_(1:2));
R.rear = sum(R.ratio(3:4) .* mu_(3:4)) / sum(mu_(3:4));
R.window_s = [min(res.t(sel)) max(res.t(sel))];
end
