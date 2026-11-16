function S = shift_schedule(ep, dl, r_wheel, hyst)
%SHIFT_SCHEDULE Held-gear shift logic for a quasi-steady driver.
%
%   S = shift_schedule(engine_params, driveline_params, r_wheel [, hyst])
%
%   S.V_up(g)        : speed [m/s] at which the driver upshifts g -> g+1
%                      (g = 1 .. n_gears-1), non-decreasing in g
%   S.hyst           : downshift when V < hyst * V_up(g-1) (default 0.85)
%   S.gear(V)        : memoryless gear at speed V (1 + #thresholds below V)
%   S.step(gPrev, V) : the gear held at V, coming from gPrev (hysteresis)
%   S.trace(V, closed): gear held along a speed trace (sequential, with
%                      hysteresis; two passes when the track is closed)
%   S.rpm(V, gear)   : engine rpm for that speed in that gear
%
% WHY (25 Oct 2026). wheel_force_at_speed picks, at every speed on its own,
% the gear with the most wheel force. That is the right FORCE, but a wrong
% shift COUNT: wherever two gears' force curves are within dyno noise the
% choice flips node by node, and once a gearshift torque cut exists the cut
% itself drops the speed back under the shift point and re-triggers the
% shift -- a feedback loop that produced 43 "upshifts" in a 75 m
% Acceleration run. A real driver holds a gear and shifts once; after an
% upshift the engine sits ~27 % lower in rpm (1st->2nd on this box), so a
% small speed loss during the cut never calls for a downshift. Hence:
%   upshift   when V rises above V_up(g)
%   downshift when V falls below hyst * V_up(g-1)   (late, under braking)
%
% V_up(g) is the single switch speed that minimises the time to accelerate
% through the two gears' legal overlap band:
%   t(V*) = int_{Vlo}^{V*} m/F_g dV + int_{V*}^{Vhi} m/F_{g+1} dV
% dt/dV* = 0 <=> F_g(V*) = F_{g+1}(V*); with several noisy crossings the
% global minimum of t over a grid is taken instead. Mass, driveline
% efficiency and wheel radius are common to both gears and drop out.

if nargin < 4 || isempty(hyst), hyst = 0.85; end
nG = dl.n_gears;
G  = gear_total_ratio(1:nG, dl);
k  = 2*pi*r_wheel/60;                       % V = rpm * k / G
V_up = zeros(1, max(nG-1, 0));
nGrid = 200;
for g = 1:nG-1
    Vlo = ep.min_usable_rpm * k / G(g+1);    % next gear becomes usable
    Vhi = ep.redline_rpm   * k / G(g);       % this gear hits the limiter
    if Vlo >= Vhi                            % no overlap: forced shift at redline
        V_up(g) = Vhi;  continue;
    end
    Vg = linspace(Vlo, Vhi, nGrid)';
    Tg = engine_torque_cached(Vg * G(g)   / k, ep);
    Tn = engine_torque_cached(Vg * G(g+1) / k, ep);
    invg = 1 ./ max(Tg * G(g),   1e-6);
    invn = 1 ./ max(Tn * G(g+1), 1e-6);
    % J(j): time with the switch made BEFORE grid point j (j = 1 .. nGrid+1)
    J = [0; cumsum(invg)] + [flipud(cumsum(flipud(invn))); 0];
    [~, j] = min(J);
    if j > nGrid, V_up(g) = Vhi; else, V_up(g) = Vg(j); end
end
% 16 Nov 2026 (rev B D11): a fixed-upshift driver (ep.upshift_rpm) shifts no later than the speed where gear g reaches it
if isfield(ep, 'upshift_rpm') && ~isempty(ep.upshift_rpm) && isfinite(ep.upshift_rpm) && nG > 1
    V_up = min(V_up, ep.upshift_rpm * k ./ G(1:nG-1));
end
V_up = cummax(V_up);                          % guard: schedule must be monotone
S.V_up = V_up;
S.hyst = hyst;
S.gear  = @(V) reshape(1 + sum(V(:) > V_up, 2), size(V));
S.step  = @(gPrev, V) stepGear(gPrev, V, V_up, hyst, nG);
S.trace = @(V, closed) traceGear(V, V_up, hyst, nG, closed);
S.rpm   = @(V, gear) reshape(V(:) .* reshape(G(gear(:)), [], 1) / k, size(V));
end

function g = stepGear(g, V, V_up, hyst, nG)
if ~isfinite(g) || g < 1, g = 1 + sum(V > V_up); return; end
while g < nG && V > V_up(g),            g = g + 1; end
while g > 1  && V < hyst * V_up(g - 1), g = g - 1; end
end

function gear = traceGear(V, V_up, hyst, nG, closed)
sz = size(V); V = V(:); n = numel(V);
gear = zeros(n, 1);
g = NaN;
nPass = 1; if nargin >= 5 && closed, nPass = 2; end
for p = 1:nPass
    for i = 1:n
        g = stepGear(g, V(i), V_up, hyst, nG);
        gear(i) = g;
    end
end
gear = reshape(gear, sz);
end
