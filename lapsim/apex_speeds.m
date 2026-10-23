function V_corner = apex_speeds(kappa, ggv, V_cap)
%APEX_SPEEDS Max speed permitted by lateral grip alone at each track node.
%   V_corner = apex_speeds(kappa, ggv, V_cap)
%   kappa : curvature 1/R(s) [1/m], vector, same length as the track
%           distance vector (0 on straights)
%   ggv   : struct from build_ggv.m
%   V_cap : speed to report on straights / very low curvature (e.g. the
%           top of the GGV speed grid) -- effectively "uncapped by corner"
%
% Solves ay_max(V) = V^2 * kappa for V at each node by fixed-point
% iteration (ay_max itself depends weakly on V through aero downforce,
% so a few iterations are enough):
%   V_{i+1} = sqrt( ay_max(V_i) / kappa )
% Started from V_cap, the iterates decrease monotonically to the LARGEST
% speed the car can hold on that radius (the map's slope is c/kappa, with
% c the aero gain d(ay_max)/d(V^2) ~ 0.002 1/m here, so it contracts for
% every radius below ~400 m; larger radii are capped at V_cap anyway).
% ay_max already reserves the driven axle's grip for the thrust that holds
% speed against drag (sim/solve_ay_limit.m), so the apex speed is
% sustainable, not just instantaneous. It is the ax = 0 limit: for a
% rear-limited car a little squat (ax > 0) raises rear capacity, so the
% true peak |ay| of the (V, ax, ay) envelope is slightly higher and these
% apex speeds are slightly CONSERVATIVE (a steady-state corner is taken at
% constant speed, which is the ax = 0 case anyway).

if nargin < 3 || isempty(V_cap)
    V_cap = ggv.V(end);
end

n = numel(kappa);
V_corner = V_cap * ones(1, n);

idx = abs(kappa) > 1e-6;
kap = abs(kappa(idx));

V = V_cap * ones(1, sum(idx)); % initial guess
for it = 1:15
    [ay_max, ~, ~] = ggv_lookup(V, ggv);
    V_new = sqrt(max(ay_max, 0.1) ./ kap);
    V_new = min(V_new, V_cap);
    if max(abs(V_new - V)) < 1e-3
        V = V_new; break
    end
    V = V_new;
end

V_corner(idx) = V;

end
