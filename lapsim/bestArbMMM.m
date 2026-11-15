function [c, info] = bestArbMMM(c, aF, aR, V, opts)
%BESTARBMMM Anti-roll-bar pair that maximises the yaw-moment-diagram trimmed lateral limit (3 Nov 2026).
% Milliken RCVD ch. 8: the steady-state trimmed limit is the setup objective; Smith, Tune to Win ch. 6: the bars set the
% front/rear roll-stiffness split (and so the lateral load-transfer distribution). Bounded compass search on the
% normalised box [aF] x [aR] (N m/deg), start at the centre, steps 1/4 -> 1/16 of the box (44 / 31 N m/deg on the
% registry box) from the best point of a 3 x 3 box scan, half-plane MMM grid (mmdOneSided). Only improving moves are taken, so the search never steps into the
% limit-oversteer cliff (stiff rear on a rear-biased car: trimmed limit collapses ~30 %, see dev_mr003_arbprobe).
%   [c, info] = bestArbMMM(c)            box from carRegistry, V = 15 m/s (the ayCalibration speed)
if nargin < 2 || isempty(aF) || nargin < 3 || isempty(aR)
    R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
    aF = bnd('setup.arbFront_NmPerDeg'); aR = bnd('setup.arbRear_NmPerDeg');
end
if nargin < 4 || isempty(V), V = 15; end
if nargin < 5, opts = struct(); end
% V may be a vector: the objective is then the MINIMUM trimmed limit over those speeds (3 Nov, stage 1i try 1: bars picked
% at 15 m/s alone sat next to the low-speed oversteer cliff, so the multi-speed calibration collapsed at 9.8 m/s for ~25 %
% of the samples - bimodal autocross / skidpad times). opts.coarse: coarse MMM grid for the search (mmdOneSided).
co = getfield_or(opts, 'coarse', false); n = 0;
f = @(u) minAy(c, aF(1) + u(1) * diff(aF), aR(1) + u(2) * diff(aR), V, co);
% Start: best of a 3 x 3 scan of the box. A centre start stalls when the centre lies on the limit-oversteer plateau (trimmed
% limit ~flat there, so no compass move improves) - stage 1h found bimodal points (e.g. 222 vs ~400 at the same layout).
% opts.start [front rear] N m/deg (16 Nov 2026, the surface warm start): begin the compass search there with a 1/8-box
% step instead of the 3 x 3 scan - a neighbouring car's optimum is a better start than any fixed scan once the
% objective is smooth (trim band, L-S5-trimBand); the scan still runs when no start is given.
st = getfield_or(opts, 'start', []);
D = [1 0; -1 0; 0 1; 0 -1];
if numel(st) == 2 && all(isfinite(st))
    u = min(max([(st(1) - aF(1)) / diff(aF), (st(2) - aR(1)) / diff(aR)], 0), 1); fu = f(u); n = n + 1; h = 0.125;
else
    [g1, g2] = meshgrid([0 0.5 1]); G = [g1(:) g2(:)]; fg = arrayfun(@(i) f(G(i, :)), 1:9); n = n + 9;
    [fu, ib] = max(fg); u = G(ib, :); h = 0.25;
end
while h >= 0.0625
    moved = false;
    for d = 1:4
        v = min(max(u + h * D(d, :), 0), 1); if isequal(v, u), continue, end
        fv = f(v); n = n + 1; if fv > fu + 1e-4, u = v; fu = fv; moved = true; break, end
    end
    if ~moved, h = h / 2; end
end
c.setup.arbFront_NmPerDeg = aF(1) + u(1) * diff(aF); c.setup.arbRear_NmPerDeg = aR(1) + u(2) * diff(aR);
info = struct('arbF', c.setup.arbFront_NmPerDeg, 'arbR', c.setup.arbRear_NmPerDeg, 'ayMMM_g', fu, 'nEval', n);
end

function a = minAy(c, f, r, V, co)
c.setup.arbFront_NmPerDeg = f; c.setup.arbRear_NmPerDeg = r;
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
cd = carDerive(c, 'standard'); a = Inf;
for k = 1:numel(V)
    try, m = yawMomentDiagram(cd, V(k), mmdOneSided(c, V(k), co)); ak = m.ayMaxTrim_g; catch, ak = -Inf; end
    if ~isfinite(ak), ak = -Inf; end
    a = min(a, ak);
end
end
