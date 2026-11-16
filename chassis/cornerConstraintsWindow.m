function [CC, info] = cornerConstraintsWindow(S, W, car, opts)
%CORNERCONSTRAINTSWINDOW Corner constraints whose station-plane boxes span the Step 6 station WINDOW (16 Nov 2026).
% Pickups first (user, 16 Nov 2026: "the chassis was always meant to be defined by the pickups"; "Corners choose in
% window"): the corner solve chooses where the hoop and post planes sit inside the window and the frame follows the
% pickups. A wishbone's kinematics depend only on its inboard pivot axis, so a pickup may slide along that axis to meet
% a plane, or the plane may move along X to meet the axis - the widened boxes give the solver both.
%
%   [CC, info] = cornerConstraintsWindow(S, W, car)         S = frameStations at the Step 6 pick,
%   [CC, info] = cornerConstraintsWindow(S, W, car, opts)   W = layoutMass opt.window (optimizeFrameLayout R.window)
%   opts  as chassis/cornerConstraints, plus
%     .postWindow_mm  [lo hi] shift of the rear-post plane (default [0 0]: frameStations has no post variable yet)
%     .windowVars     which window rows move a plane (default {'dFH', 'dMH'})
% The pairs that share a plane keep their hoop couplings (+-tol): FURAI / FLRAI (Front Hoop), RUFAI / RLFAI (Main Hoop,
% lean held at the pick), RURAI / RLRAI (rear post). Their boxes are widened in X from the pick's plane to:
%   FH X       = S.fh.x + ([lo hi] - best) of window row dFH
%   MH base X  = S.mh.x + ([lo hi] - best) of window row dMH (the leaned plane translates)
% Other window rows (cockpit, engine, diff, lean) move no pickup plane: they stay at the pick (the Step 6 re-check after
% the corner solve covers them). info.planes: the X ranges used; info.base: the cornerConstraints info.
if nargin < 3, car = struct(); end
if nargin < 4 || isempty(opts), opts = struct(); end
[CC, info0] = cornerConstraints(S, car, opts);
tol = getfield_or(opts, 'tol', buildTolerance().pickup);
rng = @(name) windowShift(W, name);
dF = rng('dFH'); dM = rng('dMH'); dP = getfield_or(opts, 'postWindow_mm', [0 0]);
cf = CC.cornerBoxFront_mm; cr = CC.cornerBoxRear_mm;
for f = {'upper_mr', 'lower_mr'}                       % Front Hoop plane
    cf.(f{1})(:, 1) = S.fh.x + [dF(1) - tol; dF(2) + tol];
end
if ~getfield_or(opts, 'rearCage', true)                % Main Hoop plane (rear cage off): X shifts with the plane
    for f = {'upper_mf', 'lower_mf'}
        cr.(f{1})(1, 1) = cr.(f{1})(1, 1) + dM(1); cr.(f{1})(2, 1) = cr.(f{1})(2, 1) + dM(2);
    end
end                                                    % rear cage (default, user 16 Nov 2026): RUFAI / RLFAI are free of the MH
for f = {'upper_mr', 'lower_mr'}                       % rear post plane
    cr.(f{1})(:, 1) = S.post.x + [dP(1) - tol; dP(2) + tol];
end
CC.cornerBoxFront_mm = cf; CC.cornerBoxRear_mm = cr;
info = struct('base', info0, 'planes', struct('frontHoopX', S.fh.x + dF, 'mainHoopBaseX', S.mh.x + dM, ...
    'rearPostX', S.post.x + dP), 'window', W);
end

function d = windowShift(W, name)
% [lo hi] - best of one window row; [0 0] when the variable is not in the window (held or fixed)
d = [0 0];
if isempty(W), return, end
i = find(strcmp({W.variable}, name), 1);
if ~isempty(i), d = [W(i).lo, W(i).hi] - W(i).best; end
end
