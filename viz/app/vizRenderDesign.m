function H = vizRenderDesign(ax, car, opts)
%VIZRENDERDESIGN Shaded 3-D render of the whole suspension at ride height:
% every wishbone, kingpin, tie rod, pushrod, rocker and damper as a lit
% tube / ball / plate, all four wheels as translucent tyres with rims, the
% chassis side-structure envelope and the Front / Main Hoop planes, on a
% ground plate - the design-review picture of the rebuilt
% FSAE_Suspension_Sim's io/renderDesign.m (29 Sep 2026), ported to the
% suite's car struct on 8 Oct 2026. Any car works (the v6 placeholder
% geometry as much as a ranked-optimizer answer); a ranked design struct
% (optimizeCornerRanked result .corner per axle) can be drawn directly.
%
%   H = vizRenderDesign(ax, car)
%   H = vizRenderDesign(ax, car, opts)
%     opts.view      'iso' (default) | 'front' | 'side' | 'top' | [az el]
%     opts.theme     'dark' (default: the app) | 'light' (reports, PNGs)
%     opts.envelope  draw the chassis envelope (default true)
%     opts.corners   struct with .front / .rear ranked corner structs to
%                    draw instead of the car's hardpoints
%     opts.ayG       body roll + steer at this lateral g (default 0: ride)
%   H.ax, H.views (the four named views, for a view button row)
if nargin < 3 || isempty(opts), opts = struct(); end
viewName = getfield_or(opts, 'view', 'iso');
theme = getfield_or(opts, 'theme', 'dark');
rp = rankedParams(car);
if isfield(opts, 'corners') && ~isempty(opts.corners)
    cF = opts.corners.front; cR = opts.corners.rear;
else
    [hpF, hpR] = carHardpoints(car);
    cF = hpToCorner(hpF, rp, 'front'); cR = hpToCorner(hpR, rp, 'rear');
end
dark = strcmp(theme, 'dark');
if dark, bg = [0.10 0.10 0.12]; ground = [0.17 0.18 0.21]; env = [0.45 0.62 0.90]; hoop = [0.55 0.65 0.85];
else, bg = [1 1 1]; ground = [0.93 0.93 0.93]; env = [0.55 0.70 0.90]; hoop = [0.45 0.55 0.75]; end
cla(ax, 'reset');
hold(ax, 'on');
ax.Color = bg;
for c = {cF, cR}
    for side = [1 -1]
        drawCorner(ax, c{1}, side, rp);
    end
end
if getfield_or(opts, 'envelope', true), drawEnvelope(ax, rp, env, hoop, ground); end
axis(ax, 'equal'); axis(ax, 'off');
lighting(ax, 'gouraud');
delete(findall(ax, 'Type', 'light'));
camlight(ax, 'headlight'); camlight(ax, 'left');
H.views = struct('iso', [-38 18], 'front', [-90 0], 'side', [0 0], 'top', [0 90]);
if ischar(viewName) || isstring(viewName), v = H.views.(char(viewName)); else, v = viewName; end
view(ax, v);
if any(strcmp(viewName, {'front', 'side', 'top'})), camproj(ax, 'orthographic'); else, camproj(ax, 'perspective'); end
H.ax = ax;
end

function drawCorner(ax, c, side, rp)
m = @(p) p .* [1 side 1];
pose = solveCornerR(c, 0, 0);
steel = [0.30 0.32 0.36]; kingpin = [0.60 0.62 0.66]; joint = [0.08 0.08 0.09];
tie = [0.90 0.50 0.15]; push = [0.20 0.52 0.90]; damper = [0.92 0.75 0.12];
for arm = [c.upper, c.lower]
    tube(ax, m(arm.bj), m(arm.mf), 8, steel);
    tube(ax, m(arm.bj), m(arm.mr), 8, steel);
end
tube(ax, m(c.upper.bj), m(c.lower.bj), 12, kingpin);
tube(ax, m(c.tie.outer), m(c.tie.inner), 6, tie);
joints = [c.upper.bj; c.upper.mf; c.upper.mr; c.lower.bj; c.lower.mf; c.lower.mr; c.tie.outer; c.tie.inner];
if isfield(c, 'rocker')
    tube(ax, m(c.pushrod.outer), m(c.rocker.pushrod), 7, push);
    tube(ax, m(c.rocker.damper), m(c.damper.chassis), 14, damper);
    pivot = (c.rocker.p1 + c.rocker.p2) / 2;
    patch(ax, 'XData', [pivot(1) c.rocker.pushrod(1) c.rocker.damper(1)], ...
        'YData', side * [pivot(2) c.rocker.pushrod(2) c.rocker.damper(2)], ...
        'ZData', [pivot(3) c.rocker.pushrod(3) c.rocker.damper(3)], 'FaceColor', push, 'EdgeColor', 'none');
    tube(ax, m(c.rocker.p1), m(c.rocker.p2), 10, steel);
    joints = [joints; c.pushrod.outer; c.rocker.pushrod; c.rocker.damper; c.damper.chassis];
end
for j = 1:size(joints, 1), ball(ax, m(joints(j, :)), 11, joint); end
w = c.wheel; if ~isfield(w, 'rimRadius'), w.rimRadius = rp.rimRadius; end
wheel(ax, m(pose.WC), pose.spin .* [1 side 1], w);
end

function tube(ax, a, b, r, colour)
[X, Y, Z] = cylinder(r, 16);
d = b - a; L = norm(d);
if L < 1e-9, return, end
R = frameFor(d / L);
P = R * [X(:) Y(:) Z(:) * L].';
surf(ax, reshape(P(1,:), size(X)) + a(1), reshape(P(2,:), size(X)) + a(2), reshape(P(3,:), size(X)) + a(3), ...
    'FaceColor', colour, 'EdgeColor', 'none', 'SpecularStrength', 0.3, 'DiffuseStrength', 0.8);
end

function ball(ax, c, r, colour)
[X, Y, Z] = sphere(16);
surf(ax, r*X + c(1), r*Y + c(2), r*Z + c(3), 'FaceColor', colour, 'EdgeColor', 'none', 'SpecularStrength', 0.3);
end

function wheel(ax, c, s, w)
R = frameFor(s);
t = linspace(0, 2*pi, 72);
parts = {w.radius, 0.35, [0.08 0.08 0.08]; w.rimRadius, 0.9, [0.78 0.79 0.82]};
for k = 1:2
    [r, alpha, colour] = parts{k, :};
    [T, Hh] = meshgrid(t, [-w.width/2, w.width/2]);
    P = R * [r*cos(T(:)) r*sin(T(:)) Hh(:)].';
    surf(ax, reshape(P(1,:), size(T)) + c(1), reshape(P(2,:), size(T)) + c(2), reshape(P(3,:), size(T)) + c(3), ...
        'FaceColor', colour, 'FaceAlpha', alpha, 'EdgeColor', 'none');
end
for h = [-1 1] * w.width/2
    [T, Rr] = meshgrid(t, [w.rimRadius, w.radius]);
    P = R * [Rr(:).*cos(T(:)) Rr(:).*sin(T(:)) h*ones(numel(T), 1)].';
    surf(ax, reshape(P(1,:), size(T)) + c(1), reshape(P(2,:), size(T)) + c(2), reshape(P(3,:), size(T)) + c(3), ...
        'FaceColor', [0.08 0.08 0.08], 'FaceAlpha', 0.35, 'EdgeColor', 'none');
end
end

function R = frameFor(z)
% rotation whose third column is the unit vector z
z = z(:)' / norm(z);
x = cross(z, [0 0 1]);
if norm(x) < 1e-6, x = cross(z, [1 0 0]); end
x = x / norm(x);
R = [x.' cross(z, x).' z.'];
end

function drawEnvelope(ax, rp, env, hoop, ground)
x = [-250, rp.wheelbase + 200];
z = rp.sisFloorHeight + [0 rp.sisHeight];
for y = [-1 1] * rp.chassisHalfWidth
    patch(ax, x([1 2 2 1]), y * [1 1 1 1], z([1 1 2 2]), env, 'FaceAlpha', 0.10, 'EdgeColor', env);
end
for hx = [rp.frontHoopX, rp.mainHoopX]
    plot3(ax, hx * [1 1 1 1 1], rp.chassisHalfWidth * [-1 1 1 -1 -1], z([1 1 2 2 1]), '--', 'Color', hoop, 'LineWidth', 1);
end
patch(ax, [-500 rp.wheelbase+500 rp.wheelbase+500 -500], [-900 -900 900 900], [0 0 0 0], ground, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
end
