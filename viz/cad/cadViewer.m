function H = cadViewer(ax, car, opts)
%CADVIEWER Build the posed-CAD scene once (one patch per part under an
% hgtransform per rigid body) with the "insight" overlays, and return an
% update function that re-poses and re-colours everything in place.
%
%   H = cadViewer(ax, car)
%   H = cadViewer(ax, car, opts)
%     ax            axes to draw into ([] = a new dark figure)
%     opts.model    a cadModel (default cadModel(car, opts.cad))
%     opts.cad      options for cadModel (folder, scale, ...)
%     opts.show     cellstr of overlays (default {'forces','gripUse','rollCentre'}):
%        'forces'     Fx / Fy / Fz arrows at each contact patch (teal / violet / green)
%        'loadHeat'   each wheel coloured by Fz / static Fz (blue = unloaded,
%                     grey = static, red = 2x static)
%        'gripUse'    a bar beside each wheel: |F| / (mu Fz), the friction-circle
%                     utilisation - 1.0 (the red ring) is that tyre's limit
%        'slip'       the tyre heading (white) against its velocity (amber): the
%                     angle between them is the slip angle
%        'rollCentre' the instant-axis construction: arm traces -> instant centre
%                     -> contact-patch lines -> roll centre, per axle
%        'camber'     camber-to-ground label above each wheel
%        'aero'       the downforce arrow at the centre of pressure
%     opts.forceScale_mmPerN   arrow length per newton (default 0.25)
%     opts.ground   [xMin xMax yMin yMax] mm for the ground plane ('auto')
%     opts.groundStep   grid spacing mm (default 250)
%     opts.view     [az el] (default [-35 18]), opts.lights (true), opts.title
%
%   H.ax, H.M, H.tf.(body) (hgtransforms), H.patch (one per part), H.ov (overlay
%   handles), H.pal, H.opts
%   info = H.update(state, loads)     also accepts H.update(H, state, loads)
%     state  as poseCar (roll_deg, pitch_deg, heave_mm, yaw_deg, x_mm, y_mm,
%            travel_mm, steer_deg) plus V_mps for the aero arrow
%     loads  all optional, order [FL FR RL RR]: Fx, Fy, Fz (N), util (friction-
%            ellipse utilisation from maneuverSim), alpha_deg (slip angles),
%            camber_deg (to ground), mu (peak friction, default car.tires.muyAssumed),
%            Fdown_N (else 0.5 rho V^2 ClA), ax_g, ay_g
%     info   P (the poseCar result), util, FzRatio, Fdown_N, alpha_deg, camber_deg
%
% WHY THESE OVERLAYS. A tyre makes force by slip; the most it can make is
% mu * Fz, the radius of its friction circle. The grip-use bar is |F| / (mu Fz):
% the car is "at the limit" the moment the FIRST tyre's bar reaches the ring.
% The other overlays show what moved that bar: 'loadHeat' / 'forces' show
% lateral and longitudinal load transfer taking Fz (and hence capacity) off
% the inside tyres and piling it on the outside ones (where mu falls with
% load - load sensitivity, so the pair loses grip); 'camber' shows the outer
% wheel losing its negative camber as the body rolls; 'slip' shows the slip
% angle growing past the tyre's peak; 'rollCentre' shows the geometric share
% of the transfer (the higher the RC, the more goes through the links and the
% less through the springs); 'aero' shows the extra Fz that only arrives with
% speed. Smith, Tune to Win ch. 1-2; Guiggiani ch. 2 and 6.
if nargin < 3 || isempty(opts), opts = struct(); end
if nargin < 2 || isempty(car), car = carDefault(); end
pal = vizPalette();
if nargin < 1 || isempty(ax)
    fig = figure('Color', pal.bg, 'Visible', getfield_or(opts, 'visible', 'on'), 'Position', [80 80 1100 700]);
    ax = axes('Parent', fig);
end
M = getfield_or(opts, 'model', []);
if isempty(M), M = cadModel(car, getfield_or(opts, 'cad', struct())); end
show = getfield_or(opts, 'show', {'forces', 'gripUse', 'rollCentre'});
if ischar(show), show = {show}; end
showOv = @(n) any(strcmpi(show, n));
fScale = getfield_or(opts, 'forceScale_mmPerN', 0.25);
gStep = getfield_or(opts, 'groundStep', 250);

hold(ax, 'on'); axis(ax, 'equal');
ax.Color = pal.axesBg; ax.XColor = pal.axisLine; ax.YColor = pal.axisLine; ax.ZColor = pal.axisLine;
ax.GridColor = pal.gridLine; ax.GridAlpha = 0.35; grid(ax, 'on');
if isprop(ax, 'Clipping'), ax.Clipping = 'off'; end
xlabel(ax, 'x (mm, forward)', 'Color', pal.axisLine); ylabel(ax, 'y (mm, left)', 'Color', pal.axisLine); zlabel(ax, 'z (mm, up)', 'Color', pal.axisLine);
title(ax, getfield_or(opts, 'title', 'FSAE_SimSuite - posed CAD'), 'Color', pal.text, 'FontWeight', 'bold', 'Interpreter', 'none');

% ---- ground plane ----
allV = cat(1, M.parts.vertices);
g = getfield_or(opts, 'ground', 'auto');
if ischar(g)
    g = [min(allV(:, 1)) - 700, max(allV(:, 1)) + 700, min(allV(:, 2)) - 700, max(allV(:, 2)) + 700];
end
H = struct();
H.ground = patch(ax, [g(1) g(2) g(2) g(1)], [g(3) g(3) g(4) g(4)], [-1 -1 -1 -1], pal.ground, 'EdgeColor', 'none', ...
    'HandleVisibility', 'off', 'FaceLighting', 'none');
xg = ceil(g(1)/gStep)*gStep : gStep : floor(g(2)/gStep)*gStep;
yg = ceil(g(3)/gStep)*gStep : gStep : floor(g(4)/gStep)*gStep;
if numel(xg) + numel(yg) < 400
    for x = xg, plot3(ax, [x x], [g(3) g(4)], [0 0], '-', 'Color', pal.gridLine, 'LineWidth', 0.5, 'HandleVisibility', 'off'); end
    for y = yg, plot3(ax, [g(1) g(2)], [y y], [0 0], '-', 'Color', pal.gridLine, 'LineWidth', 0.5, 'HandleVisibility', 'off'); end
end

% ---- one hgtransform per body, one patch per part ----
H.tf = struct();
for k = 1:numel(M.bodies)
    H.tf.(M.bodies{k}) = hgtransform('Parent', ax);
end
H.patch = gobjects(1, numel(M.parts));
H.wheelPatch = struct();
for k = 1:numel(M.parts)
    p = M.parts(k);
    H.patch(k) = patch('Parent', H.tf.(p.body), 'Vertices', p.vertices, 'Faces', p.faces, ...
        'FaceColor', p.color, 'EdgeColor', 'none', 'FaceAlpha', p.alpha, 'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.4, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.2, 'BackFaceLighting', 'reverselit');
    if strncmp(p.name, 'wheel_', 6), H.wheelPatch.(p.corner) = H.patch(k); end
end

% ---- overlays (axes children, re-positioned in world coordinates) ----
ov = struct();
C = M.corners;
R = M.wheel.radius_mm;
if showOv('forces')
    for k = 1:4
        c = C{k};
        ov.fx.(c) = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', pal.pushrod, 'LineWidth', 2, 'AutoScale', 'off', 'MaxHeadSize', 0.6, 'HandleVisibility', 'off');
        ov.fy.(c) = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', pal.tieRod, 'LineWidth', 2, 'AutoScale', 'off', 'MaxHeadSize', 0.6, 'HandleVisibility', 'off');
        ov.fz.(c) = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', pal.damper, 'LineWidth', 2, 'AutoScale', 'off', 'MaxHeadSize', 0.6, 'HandleVisibility', 'off');
    end
end
if showOv('gripUse')
    for k = 1:4
        c = C{k};
        ov.bar.(c) = patch(ax, 'Vertices', zeros(8, 3), 'Faces', boxFaces(), 'FaceColor', [0.3 0.8 0.4], 'EdgeColor', 'none', ...
            'FaceLighting', 'none', 'HandleVisibility', 'off');
        ov.ring.(c) = plot3(ax, nan(1, 5), nan(1, 5), nan(1, 5), '-', 'Color', pal.contactPatch, 'LineWidth', 1.5, 'HandleVisibility', 'off');
        ov.barTxt.(c) = text(ax, 0, 0, 0, '', 'Color', pal.text, 'FontSize', 9, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end
end
if showOv('slip')
    for k = 1:4
        c = C{k};
        ov.head.(c) = plot3(ax, [0 0], [0 0], [0 0], '-', 'Color', [0.95 0.95 0.95], 'LineWidth', 1.8, 'HandleVisibility', 'off');
        ov.vel.(c) = plot3(ax, [0 0], [0 0], [0 0], '-', 'Color', pal.plotMarker, 'LineWidth', 2.2, 'HandleVisibility', 'off');
        ov.slipTxt.(c) = text(ax, 0, 0, 0, '', 'Color', pal.plotMarker, 'FontSize', 8);
    end
end
if showOv('rollCentre')
    for an = {'front', 'rear'}
        a = an{1};
        ov.rcArm.(a) = gobjects(1, 4);
        for j = 1:4
            ov.rcArm.(a)(j) = plot3(ax, [0 0], [0 0], [0 0], ':', 'Color', pal.textDim, 'LineWidth', 1, 'HandleVisibility', 'off');
        end
        ov.rcLine.(a) = gobjects(1, 2);
        for j = 1:2
            ov.rcLine.(a)(j) = plot3(ax, [0 0], [0 0], [0 0], '--', 'Color', pal.bellcrank, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end
        ov.rcPt.(a) = plot3(ax, 0, 0, 0, 'o', 'MarkerSize', 8, 'MarkerFaceColor', pal.bellcrank, 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
        ov.icPt.(a) = plot3(ax, [0 0], [0 0], [0 0], 's', 'MarkerSize', 6, 'MarkerFaceColor', pal.textDim, 'MarkerEdgeColor', 'k', 'LineStyle', 'none', 'HandleVisibility', 'off');
        ov.rcTxt.(a) = text(ax, 0, 0, 0, '', 'Color', pal.bellcrank, 'FontSize', 9, 'FontWeight', 'bold');
    end
end
if showOv('camber')
    for k = 1:4
        c = C{k};
        ov.camTxt.(c) = text(ax, 0, 0, 0, '', 'Color', pal.text, 'FontSize', 9, 'HorizontalAlignment', 'center');
    end
end
if showOv('aero')
    ov.aero = quiver3(ax, 0, 0, 0, 0, 0, 0, 'Color', [0.35 0.75 1.0], 'LineWidth', 2.5, 'AutoScale', 'off', 'MaxHeadSize', 0.8, 'HandleVisibility', 'off');
    ov.aeroTxt = text(ax, 0, 0, 0, '', 'Color', [0.35 0.75 1.0], 'FontSize', 9, 'FontWeight', 'bold');
end
H.ov = ov;

if getfield_or(opts, 'lights', true)
    light(ax, 'Position', [1 -1 2], 'Style', 'infinite');
    light(ax, 'Position', [-1 1 1], 'Style', 'infinite', 'Color', [0.35 0.35 0.4]);
end
v = getfield_or(opts, 'view', [-35 18]);
view(ax, v(1), v(2));
H.ax = ax; H.M = M; H.pal = pal; H.opts = opts; H.show = show; H.car = car;
H.update = @updateScene;
updateScene(struct(), struct());

    % ------------------------------------------------------------------
    function info = updateScene(varargin)
        % info = update(state, loads)  or  update(H, state, loads)
        args = varargin;
        if ~isempty(args) && isstruct(args{1}) && isfield(args{1}, 'update'), args = args(2:end); end
        state = struct(); loads = struct();
        if numel(args) >= 1 && ~isempty(args{1}), state = args{1}; end
        if numel(args) >= 2 && ~isempty(args{2}), loads = args{2}; end
        P = poseCar(M, state);
        fn = fieldnames(P.T);
        for i = 1:numel(fn)
            if isfield(H.tf, fn{i}), set(H.tf.(fn{i}), 'Matrix', P.T.(fn{i})); end
        end
        % ---- loads ----
        Fz = getfield_or(loads, 'Fz', M.FzStatic_N); Fz = Fz(:)';
        Fx = getfield_or(loads, 'Fx', zeros(1, 4)); Fx = Fx(:)';
        Fy = getfield_or(loads, 'Fy', zeros(1, 4)); Fy = Fy(:)';
        mu = getfield_or(loads, 'mu', M.mu); if isscalar(mu), mu = mu * ones(1, 4); end
        util = getfield_or(loads, 'util', []);
        if isempty(util), util = hypot(Fx, Fy) ./ max(mu(:)' .* Fz, 1); end
        util = util(:)';
        alpha = getfield_or(loads, 'alpha_deg', zeros(1, 4)); alpha = alpha(:)';
        camG = getfield_or(loads, 'camber_deg', []);
        if isempty(camG), camG = zeros(1, 4); for i = 1:4, camG(i) = P.corner.(C{i}).camberGround_deg; end, end
        camG = camG(:)';
        V = getfield_or(state, 'V_mps', 0);
        Fdown = getfield_or(loads, 'Fdown_N', 0.5 * M.aero.rho * V^2 * M.aero.ClA);
        info = struct('P', P, 'util', util, 'FzRatio', Fz ./ max(M.FzStatic_N, 1), 'Fdown_N', Fdown, 'alpha_deg', alpha, 'camber_deg', camG);

        for i = 1:4
            c = C{i}; q = P.corner.(c);
            cp = q.contactPatch; out = -q.leftDir * M.sgn(i);          % outboard direction of this wheel
            if showOv('loadHeat') && isfield(H.wheelPatch, c)
                set(H.wheelPatch.(c), 'FaceColor', heatColour(Fz(i) / max(M.FzStatic_N(i), 1)));
            end
            if showOv('forces')
                vx = fScale * Fx(i) * q.heading; vy = fScale * Fy(i) * q.leftDir; vz = fScale * Fz(i) * q.up;
                set(ov.fx.(c), 'XData', cp(1), 'YData', cp(2), 'ZData', cp(3), 'UData', vx(1), 'VData', vx(2), 'WData', vx(3));
                set(ov.fy.(c), 'XData', cp(1), 'YData', cp(2), 'ZData', cp(3), 'UData', vy(1), 'VData', vy(2), 'WData', vy(3));
                set(ov.fz.(c), 'XData', cp(1), 'YData', cp(2), 'ZData', cp(3), 'UData', vz(1), 'VData', vz(2), 'WData', vz(3));
            end
            if showOv('gripUse')
                base = cp + out * (M.wheel.width_mm / 2 + 120);
                hBar = 400; u = min(max(util(i), 0), 1.6);
                set(ov.bar.(c), 'Vertices', boxVerts(base, [60 60 max(u * hBar, 2)]), 'FaceColor', useColour(util(i)));
                ring = base + [0 0 hBar];
                th = linspace(0, 2*pi, 5);
                set(ov.ring.(c), 'XData', ring(1) + 55 * cos(th), 'YData', ring(2) + 55 * sin(th), 'ZData', ring(3) * ones(size(th)));
                set(ov.barTxt.(c), 'Position', base + [0 0 u * hBar + 70], 'String', sprintf('%s %.0f%%', c, 100 * util(i)));
            end
            if showOv('slip')
                Lh = 320; ah = deg2rad(alpha(i));
                vdir = cos(ah) * q.heading - sin(ah) * q.leftDir;           % alpha > 0: velocity to the right of the heading
                h1 = cp + q.heading * Lh; v1 = cp + vdir * Lh;
                set(ov.head.(c), 'XData', [cp(1) h1(1)], 'YData', [cp(2) h1(2)], 'ZData', [cp(3) h1(3)] + 3);
                set(ov.vel.(c), 'XData', [cp(1) v1(1)], 'YData', [cp(2) v1(2)], 'ZData', [cp(3) v1(3)] + 3);
                set(ov.slipTxt.(c), 'Position', v1 + [0 0 30], 'String', sprintf('\\alpha %.1f\\circ', alpha(i)));
            end
            if showOv('camber')
                top = q.wheelCenter + [0 0 R + 120];
                set(ov.camTxt.(c), 'Position', top, 'String', sprintf('\\gamma %.1f\\circ', camG(i)));
            end
        end
        if showOv('rollCentre')
            for an = {'front', 'rear'}
                a = an{1}; A = P.axle.(a);
                segs = {A.UBJL, A.ICL; A.LBJL, A.ICL; A.UBJR, A.ICR; A.LBJR, A.ICR};
                for j = 1:4
                    s1 = segs{j, 1}; s2 = segs{j, 2};
                    set(ov.rcArm.(a)(j), 'XData', [s1(1) s2(1)], 'YData', [s1(2) s2(2)], 'ZData', [s1(3) s2(3)]);
                end
                if all(isfinite(A.RC))
                    set(ov.rcLine.(a)(1), 'XData', [A.contactL(1) A.RC(1)], 'YData', [A.contactL(2) A.RC(2)], 'ZData', [A.contactL(3) A.RC(3)]);
                    set(ov.rcLine.(a)(2), 'XData', [A.contactR(1) A.RC(1)], 'YData', [A.contactR(2) A.RC(2)], 'ZData', [A.contactR(3) A.RC(3)]);
                    set(ov.rcPt.(a), 'XData', A.RC(1), 'YData', A.RC(2), 'ZData', A.RC(3));
                    set(ov.rcTxt.(a), 'Position', A.RC + [0 0 60], 'String', sprintf('RC %s %.0f mm', a, A.rcHeight_mm));
                else
                    set(ov.rcTxt.(a), 'String', sprintf('RC %s: at infinity', a));
                end
                set(ov.icPt.(a), 'XData', [A.ICL(1) A.ICR(1)], 'YData', [A.ICL(2) A.ICR(2)], 'ZData', [A.ICL(3) A.ICR(3)]);
            end
        end
        if showOv('aero')
            xCoP = M.frontAxle_x - (1 - M.aero.CoP) * M.wheelbase_mm;      % body frame x of the centre of pressure
            pB = [xCoP; 0; 420; 1]; pw = (P.Tbody * pB)'; pw = pw(1:3);
            len = fScale * Fdown;
            set(ov.aero, 'XData', pw(1), 'YData', pw(2), 'ZData', pw(3) + len, 'UData', 0, 'VData', 0, 'WData', -len);
            set(ov.aeroTxt, 'Position', pw + [0 0 len + 60], 'String', sprintf('downforce %.0f N (%.0f%% of weight)', Fdown, 100 * Fdown / (M.mass_kg * 9.81)));
        end
    end
end

% =========================================================================
function F = boxFaces()
F = [1 3 2; 1 4 3; 5 6 7; 5 7 8; 1 2 6; 1 6 5; 2 3 7; 2 7 6; 3 4 8; 3 8 7; 4 1 5; 4 5 8];
end

function V = boxVerts(base, sz)
% box standing on `base` (its bottom-centre), size [lx ly lz]
h = sz(:)' / 2; c = base(:)' + [0 0 h(3)];
V = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] .* h + c;
end

function c = heatColour(ratio)
% 0 -> blue (unloaded), 1 -> neutral grey (static), 2 -> red (double load)
r = min(max(ratio, 0), 2);
if r <= 1, c = (1 - r) * [0.25 0.45 0.95] + r * [0.42 0.44 0.50];
else,      c = (2 - r) * [0.42 0.44 0.50] + (r - 1) * [0.95 0.30 0.30]; end
end

function c = useColour(u)
% friction-circle use: green below 0.7, amber to 0.95, red at the limit
u = min(max(u, 0), 1.2);
if u < 0.7, c = [0.30 0.80 0.45];
elseif u < 0.95, f = (u - 0.7) / 0.25; c = (1 - f) * [0.30 0.80 0.45] + f * [0.96 0.65 0.20];
else, f = min((u - 0.95) / 0.15, 1); c = (1 - f) * [0.96 0.65 0.20] + f * [0.95 0.25 0.25]; end
end
