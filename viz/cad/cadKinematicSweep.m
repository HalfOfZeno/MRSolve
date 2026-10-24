function out = cadKinematicSweep(car, corner, opts)
%CADKINEMATICSWEEP The posed CAD corner swept through heave and steer with
% the camber / toe / roll-centre annotations (24 Oct 2026) - the kinematics
% counterpart of animateEvent: no dynamics, just the linkage doing what its
% hardpoints make it do, frame by frame.
%
%   out = cadKinematicSweep(car, corner)          corner 'front' | 'rear'
%   out = cadKinematicSweep(car, corner, opts)
%     opts.travel_mm   heave sweep (default car.design.travelDesign_mm as a
%                      droop -> bump -> droop triangle, 25 frames)
%     opts.steer_deg   steer sweep after the heave (front only; default
%                      -max..+max of the rack, 25 frames; [] = none)
%     opts.roll_deg    a roll sweep of the whole car afterwards (default
%                      0 -> 3 deg -> 0, 15 frames; [] = none)
%     opts.show        cadViewer overlays (default {'rollCentre','camber'})
%     opts.view        [az el] (default looks at that axle from the front-left)
%     opts.file        'name.gif' | 'name.mp4' | 'name_%03d.png' (sprintf pattern)
%     opts.fps (12), opts.headless, opts.maxFrames
%   out.frames, out.file, out.table (frame, travel_mm, steer_deg, roll_deg,
%     camber / toe of the left wheel, RC height of the axle)
if nargin < 3 || isempty(opts), opts = struct(); end
if nargin < 2 || isempty(corner), corner = 'front'; end
if nargin < 1 || isempty(car), car = carDefault(); end
car = carDerive(car);
isFront = strcmp(validatestring(corner, {'front', 'rear'}), 'front');
tw = getfield_or(opts, 'travel_mm', []);
if isempty(tw)
    lim = car.design.travelDesign_mm;
    tw = [linspace(0, lim(1), 8), linspace(lim(1), lim(2), 12), linspace(lim(2), 0, 6)];
end
M = cadModel(car, getfield_or(opts, 'cad', struct()));
st = getfield_or(opts, 'steer_deg', ternary(isFront, linspace(-M.steer.maxSteer_deg, M.steer.maxSteer_deg, 25), []));
rl = getfield_or(opts, 'roll_deg', [linspace(0, 3, 8), linspace(3, 0, 7)]);
% the frame list: (travel, steer, roll)
F = [tw(:), zeros(numel(tw), 1), zeros(numel(tw), 1)];
if ~isempty(st), F = [F; zeros(numel(st), 1), st(:), zeros(numel(st), 1)]; end
if ~isempty(rl), F = [F; zeros(numel(rl), 1), zeros(numel(rl), 1), rl(:)]; end
maxFrames = getfield_or(opts, 'maxFrames', inf);
if size(F, 1) > maxFrames, F = F(round(linspace(1, size(F, 1), maxFrames)), :); end
fps = getfield_or(opts, 'fps', 12);
file = getfield_or(opts, 'file', '');
headless = getfield_or(opts, 'headless', ~isempty(file) || ~usejava('desktop'));
pal = vizPalette();
fig = figure('Color', pal.bg, 'Visible', ternary(headless, 'off', 'on'), 'Position', [60 60 1200 800], 'Name', ['cadKinematicSweep ' corner]);
ax = axes('Parent', fig);
H = cadViewer(ax, car, struct('model', M, 'show', {getfield_or(opts, 'show', {'rollCentre', 'camber'})}, ...
    'title', sprintf('%s corner kinematics - %s', corner, car.meta.name)));
hTxt = text(ax, 0, 0, 0, '', 'Units', 'normalized', 'Position', [0.02 0.95 0], 'Color', pal.text, 'FontName', 'Consolas', 'FontSize', 10, 'VerticalAlignment', 'top', 'Interpreter', 'none');
% camera on that axle
xAx = ternary(isFront, 0, 1000 * car.geometry.wheelbase_m);
vw = getfield_or(opts, 'view', []);
if isempty(vw)
    set(ax, 'CameraTarget', [xAx 0 250], 'CameraPosition', [xAx - 2600 * ternary(isFront, 1, -1), 2200, 1300], 'CameraViewAngle', 22);
else
    view(ax, vw);
end
% writer
vwr = []; gif = false; pngPat = '';
if ~isempty(file)
    [~, ~, ext] = fileparts(file);
    if strcmpi(ext, '.gif'), gif = true;
    elseif strcmpi(ext, '.png'), pngPat = file;
    else, vwr = VideoWriter(file, 'MPEG-4'); vwr.FrameRate = fps; open(vwr); end
end
rows = zeros(size(F, 1), 7);
cl = ternary(isFront, 'FL', 'RL'); an = ternary(isFront, 'front', 'rear');
for i = 1:size(F, 1)
    trav = zeros(1, 4); if isFront, trav(1:2) = F(i, 1); else, trav(3:4) = F(i, 1); end
    s = struct('travel_mm', trav, 'steer_deg', F(i, 2), 'roll_deg', F(i, 3));
    info = H.update(s, struct());
    q = info.P.corner.(cl); A = info.P.axle.(an);
    rows(i, :) = [i, F(i, :), q.camber_deg, q.toe_deg, A.rcHeight_mm];
    set(hTxt, 'String', sprintf('%s   travel %+5.1f mm   steer %+5.1f deg   roll %+4.1f deg\n%s wheel: camber %+6.2f deg (SAE)   toe %+6.2f deg (out +)\n%s roll centre %+6.1f mm above ground', ...
        upper(corner), F(i, 1), F(i, 2), F(i, 3), cl, q.camber_deg, q.toe_deg, an, A.rcHeight_mm));
    drawnow limitrate;
    if ~isempty(file)
        fr = getframe(fig);
        if gif
            [Ai, map] = rgb2ind(fr.cdata, 256);
            if i == 1, imwrite(Ai, map, file, 'gif', 'LoopCount', inf, 'DelayTime', 1 / fps);
            else, imwrite(Ai, map, file, 'gif', 'WriteMode', 'append', 'DelayTime', 1 / fps); end
        elseif ~isempty(pngPat)
            imwrite(fr.cdata, sprintf(pngPat, i));
        else
            writeVideo(vwr, fr);
        end
    end
end
if ~isempty(vwr), close(vwr); end
out = struct('frames', size(F, 1), 'file', file, 'corner', corner, 'fig', fig);
out.table = array2table(rows, 'VariableNames', {'frame', 'travel_mm', 'steer_deg', 'roll_deg', 'camber_deg', 'toe_deg', 'rcHeight_mm'});
if headless, close(fig); out.fig = []; end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
