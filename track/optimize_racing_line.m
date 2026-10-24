function [track_opt, info] = optimize_racing_line(track, veh, opts)
%OPTIMIZE_RACING_LINE Compute a minimum-curvature racing line within a
%track corridor (closed loop OR open point-to-point course), in place of
%driving the raw centerline.
%
%   track_opt = optimize_racing_line(track, veh)
%   track_opt = optimize_racing_line(track, veh, opts)
%   [track_opt, info] = optimize_racing_line(track, veh, opts)
%
%   track : track struct in the build_track.m schema (s, x, y, heading,
%           kappa, ds, closed, width). Closed loops (Endurance) use
%           periodic operators; open courses (Autocross, standing start)
%           use one-sided operators with the first nodes pinned to the
%           centreline (the car is staged on the line's centre) and a free
%           finish. Skidpad and Acceleration have fixed rule geometry with
%           no real freedom to optimize -- pass those straight to lap_sim.
%   veh   : vehicle struct from build_vehicle.m (needs overall_width_m)
%   opts.ridge_weight    : tie-breaker weight on sum(n^2), relative to the
%                          curvature operator's own scale (default 1e-8).
%                          Only there to make the problem strictly convex
%                          (a constant sideways shift has zero curvature
%                          cost); it is NOT a tuning knob. (Default was
%                          1e-4 before 2026-09-24 -- at FSAE corner
%                          wavelengths of 20-60 m that is as large as the
%                          curvature term itself and dragged the line
%                          toward the centreline.)
%   opts.exact_iterations: Gauss-Newton passes on the EXACT offset-curve
%                          curvature after the linear solve (default 2;
%                          0 = classic linearised minimum curvature)
%   opts.safety_margin_m : extra clearance beyond the car's physical
%                          width on each side, m (default 0.10)
%   opts.margin_m        : TOTAL distance kept from each track edge, m.
%                          When given it REPLACES the car-width + safety
%                          computation: n_max = width/2 - margin_m. The
%                          suite's events pass car.sim.racingLine.margin_m
%                          (default 0.3 + overallWidth/2) here (24 Oct 2026).
%   opts.node_weights    : N-vector of per-node multipliers on the
%                          curvature cost (default ones). The 'time' mode
%                          of lapsim/computeRacingLine.m passes speed-based
%                          weights: where the car is fast, curvature is
%                          expensive (it costs lateral grip the car is
%                          using); where it is slow, less so.
%   opts.smoothing_m     : moving-average window on the offset profile
%                          n(s) after the solve, m (default 0 = none);
%                          clipped back into the bounds afterwards
%   opts.pin_start       : open tracks only: pin the first two nodes to
%                          the centreline (default true)
%   opts.max_qp_iter     : iteration cap for the box-constrained QP
%                          (default 20*N)
%   opts.verbose         : print convergence info (default false)
%
%   track_opt : a full track struct (same schema as the input) with x,y,
%               heading,kappa,s,ds,length RECOMPUTED from the optimized
%               path geometry (not just the linearized model used to
%               solve for it -- see step 5 below). Also carries
%               track_opt.n_offset (the lateral offset profile, m,
%               positive = left of the original centerline's direction
%               of travel) and track_opt.centerline (the original input
%               track, kept for comparison/plotting). Every other field of
%               the input (width, timing_start_s, features, event ...) is
%               copied through unchanged.
%   info      : struct with J_before, J_after (integral of squared
%               curvature over the lap, EXACT offset-curve curvature, a proxy
%               for "how hard the whole lap corners"), max_offset_m, n_max_m,
%               n_clipped (nodes pinned against the track limit), and
%               qp_iterations / qp_converged / kkt_residual from the
%               box-constrained QP solver.
%
% WHY THIS MATTERS: the point-mass lap sim (lap_sim.m) drives whatever
% path (s, kappa) it is given. Every track in this project up to now has
% been the geometric CENTERLINE of the course corridor. A real driver
% does not drive the centerline -- they use the full width of the track
% to straighten out corners (the classic "outside-inside-outside" racing
% line), which lets them carry a higher apex speed and spend less time
% at the cornering-force limit. This function computes that better line
% and returns a track struct that plugs into lap_sim exactly like any
% other -- so you can directly compare "centerline lap time" vs.
% "optimized racing line lap time" for the same underlying track. The gap
% between the two is a genuinely useful design number: it is the time a
% perfect driver on an ideal line could find purely from LINE CHOICE, with
% the current tires and setup -- useful context when comparing simulated
% lap times to a team's real on-track results.
%
% THEORY -- linearized minimum-curvature optimization (full derivation
% in docs/lapsim_THEORY_AND_DESIGN_GUIDE.md Part H; this header is a
% summary). This is the same method (in simplified, toolbox-free form)
% used by several published FSAE/FS-Driverless race-line optimizers, e.g.
% Heilmeier et al., "Minimum Curvature Trajectory Planning and Control for
% an Autonomous Race Car" (2019), and originating from Braghin et al. (2008).
%
% 1. PARAMETERIZE the racing line as a signed lateral offset n(s) from
%    the given track's centerline, measured along the centerline's local
%    normal direction (positive n = to the left of the direction of
%    travel, matching this project's sign convention that positive
%    track.kappa = a left-hand turn).
%
% 2. CURVATURE of the offset path. Exactly (T, N the centreline's unit
%    tangent/left normal, primes = d/ds along the centreline):
%        q        = 1 - n*kappa_ref
%        kappa_p  = (q^2*kappa_ref + q*n'' + 2*n'^2*kappa_ref + n*n'*kappa_ref')
%                   / (q^2 + n'^2)^(3/2)
%        ds_p     = sqrt(q^2 + n'^2) * ds,   heading_p = heading + atan(n'/q)
%    To first order in n this is kappa_ref + n'', which is what the classic
%    minimum-curvature method (Braghin et al. 2008; Heilmeier et al. 2019)
%    minimises. At FSAE scale (R = 5 m, n = 1 m) the neglected 1/(1 - n*k)
%    factor is ~20%, so after the linear solve this function runs
%    opts.exact_iterations Gauss-Newton passes on the exact expression
%    (n' terms dropped in the Jacobian, kept in the evaluation).
%
% 3. MINIMISE the integral of squared curvature over the lap, weighted by
%    arc length (so a non-uniform mesh does not bias it) and by the
%    optional per-node weights:
%        J(n) = sum_i w_i*kappa_p(i)^2 + ridge*sum_i w_i*n(i)^2,
%        w = ds/mean(ds) .* node_weights
%    D2 is the finite-difference second-derivative operator on the actual
%    (possibly non-uniform) node spacing -- periodic for a closed loop,
%    one-sided (zero curvature cost at the two end nodes) for an open
%    course. The tiny ridge only removes the flat direction (a constant
%    shift n + c has zero linear curvature cost); with the box constraints
%    below the problem is bounded anyway.
%
% 4. CONSTRAIN n(s) to stay on the track: -n_max <= n(i) <= +n_max,
%    where n_max = track.width/2 - margin, margin = opts.margin_m when
%    given, else veh.overall_width_m/2 + opts.safety_margin_m (i.e. the
%    car's own half-width and a safety margin are kept off the track edge
%    on both sides). The point mass has no width; the car does -- and in
%    FSAE the cones ARE the edges (D.11.1.1 / D.12.2.2), so the CG path
%    must stay a half car-width inside them.
%
% 5. SOLVE each quadratic subproblem as a proper BOX-CONSTRAINED QP with a
%    primal active-set method (local function box_qp below): equality-
%    constrained sparse solves on the free nodes, step length limited by
%    the first bound hit, bounds released when their multiplier has the
%    wrong sign, until the KKT conditions hold. REWRITTEN 2026-09-24
%    (solver code review finding L9): the previous single clip-and-resolve
%    pass is exact only when the active set is guessed right first time;
%    with a small ridge it pinned 659 of 845 nodes and produced a line 17%
%    SLOWER than the centreline. (No Optimization Toolbox needed.)
%    Direct sparse solves are used throughout -- D2 is ill-conditioned
%    (condition number ~N^4), which rules out gradient-type iterations
%    (an earlier version used projected gradient descent and never
%    resolved the smooth part of n(s)).
%
% 6. BUILD THE FINAL TRACK GEOMETRY analytically from n(s) with the exact
%    relations in step 2 (kappa_p, ds_p, heading_p) -- NOT by
%    re-differencing the offset (x, y) point cloud, which reintroduces
%    node-to-node noise (each node is offset along its own normal) and was
%    found to give a HIGHER curvature integral than the centreline. The
%    exact relations replace the first-order ones used before 2026-09-24
%    (kappa_ref + n'', ds*(1 - kappa*n), heading + n'). x_opt, y_opt are
%    still returned for plotting/animation only.
%
% SIMPLIFICATIONS: minimizing curvature is not exactly the same as
% minimizing lap time (a true minimum-LAP-TIME line would also account
% for straight-line acceleration zones, braking points, and the
% traction-circle coupling between longitudinal and lateral grip -- see
% the more advanced "minimum time" trajectory optimization literature).
% Minimum-curvature is the standard, much simpler and very effective
% first step used across the field, and is what is implemented here. The
% speed-weighted fixed-point iteration in lapsim/computeRacingLine.m
% ('time' mode: line -> QSS speed profile -> re-weighted line, after
% Kapania et al. 2016 / Braghin et al. 2008) closes most of the gap.
%
% 24 Oct 2026: open-track support, opts.margin_m / node_weights /
% smoothing_m / pin_start added for the events' racing-line mode
% (lapsim/runEvent.m, car.sim.racingLine). Closed-track results with the
% default options are unchanged.

if nargin < 3, opts = struct(); end
closed = isfield(track, 'closed') && ~isempty(track.closed) && track.closed;
N = numel(track.s);
defaults.ridge_weight     = 1e-8;
defaults.exact_iterations = 2;
defaults.safety_margin_m  = 0.10;
defaults.margin_m         = [];
defaults.node_weights     = [];
defaults.smoothing_m      = 0;
defaults.pin_start        = true;
defaults.max_qp_iter      = 20 * N;
defaults.verbose          = false;
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = defaults.(fn{i});
    end
end

%% --- 1. First/second-derivative operators on the real spacing ---
ds = track.ds(:);    % ds(i): node i -> next(i)   (open track: ds(N) = 0, the finish node)
if closed
    idx_im1 = mod((1:N)' - 2, N) + 1;
    idx_ip1 = mod((1:N)',     N) + 1;
    h1 = ds(idx_im1);    % spacing INTO node i
    h2 = ds;             % spacing OUT of node i
    rows = [(1:N)'; (1:N)'; (1:N)'];
    cols = [idx_im1; (1:N)'; idx_ip1];
    D2 = sparse(rows, cols, [2./(h1.*(h1+h2)); -2./(h1.*h2); 2./(h2.*(h1+h2))], N, N);
    D1 = sparse(rows, cols, [-h2./(h1.*(h1+h2)); (h2-h1)./(h1.*h2); h1./(h2.*(h1+h2))], N, N);
else
    % open course: interior nodes as above, zero curvature cost at the two
    % end nodes (no neighbour on one side), one-sided first derivatives
    idx_im1 = [1; (1:N-1)'];
    idx_ip1 = [(2:N)'; N];
    dsPos = ds; dsPos(dsPos <= 0) = max(ds(ds > 0));          % the finish node's ds = 0: use the last real spacing
    h1 = dsPos(idx_im1); h1(1) = dsPos(1);
    h2 = dsPos;
    ii = (2:N-1)';
    rows = [ii; ii; ii];
    cols = [idx_im1(ii); ii; idx_ip1(ii)];
    a1 = h1(ii); a2 = h2(ii);
    D2 = sparse(rows, cols, [2./(a1.*(a1+a2)); -2./(a1.*a2); 2./(a2.*(a1+a2))], N, N);
    D1 = sparse(rows, cols, [-a2./(a1.*(a1+a2)); (a2-a1)./(a1.*a2); a1./(a2.*(a1+a2))], N, N);
    D1 = D1 + sparse([1 1 N N], [1 2 N-1 N], [-1/h2(1), 1/h2(1), -1/h1(N), 1/h1(N)], N, N);
end

kappa_ref  = track.kappa(:);
dkappa_ref = D1 * kappa_ref;
w  = ds / mean(ds);                  % arc-length weights (open track: the finish node weighs 0)
if ~isempty(opts.node_weights)
    nw = opts.node_weights(:);
    if numel(nw) ~= N, error('optimize_racing_line:nodeWeights', 'opts.node_weights must have one entry per track node (%d).', N); end
    nw = max(nw, 0); nw = nw / max(mean(nw), eps);
    w = w .* nw;
end
Wd = spdiags(w, 0, N, N);

%% --- 2. Track-limit bounds on the lateral offset ---
if ~isempty(opts.margin_m)
    margin = opts.margin_m;
else
    margin = veh.overall_width_m/2 + opts.safety_margin_m;
end
n_max = track.width/2 - margin;
if n_max <= 0
    warning('optimize_racing_line:noRoom', ...
        ['Track width leaves no room for the car plus margin (track.width ' ...
         '= %.2f m, margin = %.2f m each side) -- clamping to a token ' ...
         '2 cm of freedom. Widen the track or reduce the margin.'], ...
        track.width, margin);
    n_max = 0.02;
end
% never offset past a corner's centre of curvature (q = 1 - n*kappa > 0.2)
lb = -n_max * ones(N, 1);
ub =  n_max * ones(N, 1);
n_geo = 0.8 ./ max(abs(kappa_ref), eps);
pos = kappa_ref > 0;  neg = kappa_ref < 0;
ub(pos) = min(ub(pos),  n_geo(pos));      % left turn: centre of curvature is to the left
lb(neg) = max(lb(neg), -n_geo(neg));
if ~closed && opts.pin_start
    % standing start: the car is staged on the centre of the lane
    kPin = 1:min(2, N);
    lb(kPin) = 0; ub(kPin) = 0;
end

%% --- 3. Linear minimum-curvature QP, then Gauss-Newton on exact curvature ---
ridge = opts.ridge_weight * full(max(abs(diag(D2' * Wd * D2))));
exactJ = @(n) sum(w .* exactCurvature(n, kappa_ref, dkappa_ref, D1, D2).^2);

n = zeros(N, 1);
J_before = exactJ(n);
qp_iter = 0; qp_ok = true; kkt = 0;
for pass = 0:opts.exact_iterations
    if pass == 0
        Jm = D2;  r0 = kappa_ref;                    % kappa ~ kappa_ref + n''
    else
        q   = 1 - n .* kappa_ref;
        npp = D2 * n;
        kp  = kappa_ref ./ q + npp ./ q.^2;         % exact with n' = 0
        Jm  = spdiags(kappa_ref.^2 ./ q.^2 + 2 * kappa_ref .* npp ./ q.^3, 0, N, N) + ...
              spdiags(1 ./ q.^2, 0, N, N) * D2;
        r0  = kp - Jm * n;                          % kappa(n') ~ r0 + Jm*n'
    end
    H = Jm' * Wd * Jm + ridge * Wd;
    f = Jm' * (Wd * r0);
    [n_new, qi] = box_qp(H, f, lb, ub, n, opts.max_qp_iter);
    qp_iter = qp_iter + qi.iterations;
    if pass > 0 && exactJ(n_new) >= exactJ(n)
        break                                       % no further exact-curvature gain
    end
    n = n_new;  qp_ok = qi.converged;  kkt = qi.kkt_residual;
end
% optional smoothing of the offset profile (a driver cannot follow a
% node-to-node wiggle); clipped back inside the corridor
if opts.smoothing_m > 0
    win = max(3, round(opts.smoothing_m / mean(ds(ds > 0))));
    if closed
        nn = [n(end-win+1:end); n; n(1:win)];
        nn = movmean(nn, win);
        n = nn(win+1:win+N);
    else
        n = movmean(n, win, 'Endpoints', 'shrink');
    end
    n = min(max(n, lb), ub);
end
J_after = exactJ(n);
is_active = (n <= lb + 1e-9) | (n >= ub - 1e-9);
n_clipped = nnz(is_active);
if ~qp_ok
    warning('optimize_racing_line:qpNotConverged', ...
        'Box-constrained QP hit its iteration cap (%d); the line is feasible but may not be optimal.', opts.max_qp_iter);
end

if opts.verbose
    fprintf(['optimize_racing_line: J %.4f -> %.4f (%.1f%% reduction), max|n|=%.3f m of %.3f m allowed, ' ...
             '%d/%d nodes at track limit, %d QP iterations\n'], ...
        J_before, J_after, 100*(1 - J_after/max(J_before,eps)), max(abs(n)), n_max, n_clipped, N, qp_iter);
end

%% --- 4. Exact path geometry of the offset curve (consistent with n(s)) ---
[kappa_opt, q, dn] = exactCurvature(n, kappa_ref, dkappa_ref, D1, D2);
n_seg  = 0.5 * (n + n(idx_ip1));                    % segment i -> i+1
k_seg  = 0.5 * (kappa_ref + kappa_ref(idx_ip1));
dn_seg = zeros(N, 1);
okSeg = ds > 0;
dn_seg(okSeg) = (n(idx_ip1(okSeg)) - n(okSeg)) ./ ds(okSeg);
ds_opt = ds .* sqrt((1 - n_seg .* k_seg).^2 + dn_seg.^2);
ds_opt(~okSeg) = 0;                                  % open track: the finish node keeps ds = 0
heading_opt = track.heading(:) + atan2(dn, q);

n_row = n(:)';
normal_x = -sin(track.heading);                     % plotting / animation only
normal_y =  cos(track.heading);
x_opt = track.x + n_row .* normal_x;
y_opt = track.y + n_row .* normal_y;

%% --- 5. Assemble the output track struct (same schema as the input) ---
shape = @(v) reshape(v, size(track.s));
track_opt                = track;
track_opt.x              = x_opt;
track_opt.y              = y_opt;
track_opt.heading        = shape(heading_opt);
track_opt.ds             = shape(ds_opt);
track_opt.s              = shape([0; cumsum(ds_opt(1:end-1))]);
track_opt.length         = sum(ds_opt);
track_opt.kappa          = shape(kappa_opt);
track_opt.is_racing_line = true;
track_opt.n_offset       = n_row;
track_opt.centerline     = track;
if closed
    % closure diagnostics in the plane, as build_track.m reports them
    xe = x_opt(end) + ds_opt(end) * cos(heading_opt(end) + kappa_opt(end) * ds_opt(end) / 2);
    ye = y_opt(end) + ds_opt(end) * sin(heading_opt(end) + kappa_opt(end) * ds_opt(end) / 2);
    track_opt.closure_gap_m = hypot(xe - x_opt(1), ye - y_opt(1));
end

info = struct();
info.J_before      = J_before;
info.J_after       = J_after;
info.max_offset_m  = max(abs(n_row));
info.n_max_m       = n_max;
info.margin_m      = margin;
info.n_clipped     = n_clipped;
info.qp_iterations = qp_iter;
info.qp_converged  = qp_ok;
info.kkt_residual  = kkt;
info.closed        = closed;

end

function [kp, q, dn] = exactCurvature(n, k, dk, D1, D2)
% exact curvature of the curve offset by n(s) along the left normal
q   = 1 - n .* k;
dn  = D1 * n;
ddn = D2 * n;
kp  = (q.^2 .* k + q .* ddn + 2 * dn.^2 .* k + n .* dn .* dk) ./ (q.^2 + dn.^2).^1.5;
end

function [x, info] = box_qp(H, f, lb, ub, x0, maxIter)
%BOX_QP  min 0.5*x'*H*x + f'*x  s.t. lb <= x <= ub  (H sparse, pos. definite)
% Primal active-set method (Nocedal & Wright, Numerical Optimization,
% Alg. 16.3, specialised to bounds): every iterate is feasible and the
% objective never increases. Each iteration solves the equality-
% constrained problem on the free set; if that point is feasible it is
% accepted and the working-set multipliers are checked (the bound with
% the most wrong-sign multiplier is released -- one per iteration, which
% guarantees finite termination; releasing all at once was tried and
% cycles), otherwise the step is cut at the first bound(s) hit, which join
% the working set.
x = min(max(x0, lb), ub);
tolB = 1e-12 * max(1, max(abs([lb(isfinite(lb)); ub(isfinite(ub))])));
tolG = 1e-9 * max(1, norm(f, inf));
atL = x <= lb;  atU = x >= ub;
info.converged = false;
it = 0;
while it < maxIter
    it = it + 1;
    Wk = atL | atU;  F = ~Wk;
    xs = x;
    if any(F)
        xs(F) = H(F, F) \ (-f(F) - H(F, Wk) * x(Wk));
    end
    if all(xs(F) >= lb(F) - tolB & xs(F) <= ub(F) + tolB)
        x = min(max(xs, lb), ub);
        g = H * x + f;                      % = bound multipliers on the working set
        viol = zeros(size(x));
        viol(atL) = max(-g(atL), 0);        % at lower bound, need g >= 0
        viol(atU) = max( g(atU), 0);        % at upper bound, need g <= 0
        % a node pinned by lb == ub (the staged start) is never released
        pinned = lb >= ub - tolB;
        viol(pinned) = 0;
        if max(viol) <= tolG
            info.converged = true;
            break
        end
        [~, k] = max(viol);                 % release the most-violated bound
        atL(k) = false;  atU(k) = false;
        continue
    end
    p = xs - x;
    dec = F & p < 0;  inc = F & p > 0;
    alpha = min([1; (lb(dec) - x(dec)) ./ p(dec); (ub(inc) - x(inc)) ./ p(inc)]);
    x = x + max(alpha, 0) * p;
    hitL = F & x <= lb + tolB;  hitU = F & x >= ub - tolB;
    x(hitL) = lb(hitL);  x(hitU) = ub(hitU);
    atL = atL | hitL;  atU = atU | hitU;
end
g = H * x + f;
free = ~(atL | atU);
info.iterations = it;
info.kkt_residual = max([0; abs(g(free)); -g(atL); g(atU)]);
end
