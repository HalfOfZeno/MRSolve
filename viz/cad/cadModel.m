function M = cadModel(car, opts)
%CADMODEL Load (or build placeholders for) the car's CAD parts as rigid
% bodies that poseCar / cadViewer / animateEvent (viz/cad/) can move.
%
%   M = cadModel(car)
%   M = cadModel(car, opts)
%     opts.folder        STL folder (default <suite root>/cad/models - see
%                        cad/models/README.md for the expected files)
%     opts.scale         multiply STL coordinates by this (default 1 = mm)
%     opts.stlFrame      'hardpoint' (default: X rearward, Y left, Z up, the
%                        frame of car.geometry.hpFront/hpRear) or 'body'
%                        (x forward, y left, z up)
%     opts.placeholders  build a primitive stand-in for every part with no
%                        STL (default true) so the viewer works with zero
%                        files today
%     opts.verbose       print what was loaded / built
%
%   M.parts(k)    name, body, vertices (N x 3 mm, BODY frame), faces (F x 3),
%                 color, alpha, source ('stl' | 'placeholder'), file, corner
%   M.hp.(FL|FR|RL|RR), M.d.(..)   hardpoints (left corners + mirrorHardpoints)
%                 and deriveCornerGeometry link lengths, HARDPOINT frame
%   M.kin.(c)     wheel-centre travel vs lower-arm angle per corner (so
%                 poseCar can invert travel -> thetaL on each side)
%   M.steer       degPerMm: road-wheel steer (vehicle frame, + = left turn)
%                 per mm of FL rack displacement; rackTravel_mm; maxSteer_deg
%   M.cg          [x y z] mm body frame - the pivot of roll / pitch / yaw
%   M.FzStatic_N  static tyre loads [FL FR RL RR]
%   M.wheel, M.aero, M.frame, M.units, M.folder, M.bodies, M.nStl, M.nPlaceholder
%
% FRAMES. Every part is stored in the BODY frame: x forward, y to the left,
% z up, millimetres, origin = the hardpoint origin (front-axle midpoint on
% the ground at static ride). The hardpoint frame (AGENTS.md section 8: X
% rearward, Y left, Z up) maps onto it by X -> -x only, which is a
% reflection - so it is applied ONCE here, to the vertices (face winding
% flipped to keep the normals outward), and every run-time transform in
% poseCar is a proper rigid-body motion. STL files are exported in the
% hardpoint frame (cad/models/README.md); a LEFT-side corner part is
% mirrored (y -> -y) for the right corner.
%
% BODIES (what a part is attached to; the transform of a part is the
% transform of its body relative to static ride, see poseCar):
%   chassis                      the sprung mass (roll / pitch / heave / yaw)
%   upper_arm_<c>, lower_arm_<c> wishbones rotating about their chassis axes
%   upright_<c>, wheel_<c>       the upright (kingpin + spin about it); the
%                                wheel follows the upright (its own spin is not drawn)
%   tierod_<c>                   tie rod / toe link, inner point on the rack
%   pushrod_<c>, bellcrank_<c>, damper_<c>   the actuation (when hardpoints exist)
% with <c> = FL, FR, RL, RR.
%
% PLACEHOLDERS (no STL): wishbone legs and links are tubes between their
% hardpoints, the upright a tube along the kingpin plus a hub stub to the
% wheel centre and a steering arm to the tie-rod outer, the wheel a closed
% cylinder of wheelRadius x tyre width with a proud rim disc, the chassis a
% tub + two hoops + nose from car.chassis, the engine / wings boxes at their
% mass-table positions (car.mass.components).
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2 || isempty(opts), opts = struct(); end
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
folder = getfield_or(opts, 'folder', fullfile(root, 'cad', 'models'));
scale = getfield_or(opts, 'scale', 1);
stlFrame = getfield_or(opts, 'stlFrame', 'hardpoint');
usePlaceholders = getfield_or(opts, 'placeholders', true);
verbose = getfield_or(opts, 'verbose', false);
pal = vizPalette();

car = carDerive(car, 'quick');
[hpF, hpR] = carHardpoints(car);
M = struct();
M.frame = 'body: x forward, y left, z up, mm; origin = hardpoint origin (front-axle midpoint on the ground). Hardpoint frame X -> -x.';
M.units = 'mm';
M.folder = folder;
M.hp = struct('FL', hpF, 'FR', mirrorHardpoints(hpF), 'RL', hpR, 'RR', mirrorHardpoints(hpR));
M.d = struct('FL', deriveCornerGeometry(hpF), 'FR', deriveCornerGeometry(M.hp.FR), ...
             'RL', deriveCornerGeometry(hpR), 'RR', deriveCornerGeometry(M.hp.RR));
M.corners = {'FL', 'FR', 'RL', 'RR'};
M.sgn = [1 -1 1 -1];                                   % left = +1 (transient model convention)

% ---- wheel-centre travel vs lower-arm angle, per corner (sign-safe on the right) ----
thetaVec = getfield_or(car.sim, 'kinThetaVec_deg', linspace(-25, 25, 101));
for k = 1:4
    c = M.corners{k}; hp = M.hp.(c); d = M.d.(c);
    tr = nan(size(thetaVec)); ok = false(size(thetaVec));
    for i = 1:numel(thetaVec)
        [pose, flags] = solveCornerPose(hp, d, thetaVec(i), 0);
        ok(i) = flags.converged;
        tr(i) = pose.wheelCenter(3) - hp.wheel.center0(3);
    end
    th = thetaVec(ok); tr = tr(ok);
    [tr, iu] = unique(tr); th = th(iu);                % interp1 needs strictly increasing travel
    M.kin.(c) = struct('thetaL', th, 'travel_mm', tr);
end

% ---- steer: rack displacement per degree of road-wheel steer (FL, vehicle frame, + = left turn) ----
pA = solveCornerPose(hpF, M.d.FL, 0, 5); pB = solveCornerPose(hpF, M.d.FL, 0, -5);
gainNum = (computeSteerAngle(pA.spinAxis) - computeSteerAngle(pB.spinAxis)) / 10;   % deg per mm of FL rack
gain = gainNum;
if isfield(car, 'derived') && isfield(car.derived, 'steerPerRackMm_degPerMm') && isfinite(car.derived.steerPerRackMm_degPerMm) ...
        && abs(car.derived.steerPerRackMm_degPerMm) > 1e-6
    gain = sign(gainNum) * abs(car.derived.steerPerRackMm_degPerMm);   % the suite's number, with the sign resolved here
end
if ~isfinite(gain) || abs(gain) < 1e-6, gain = 0.25; end
rackTravel = getfield_or(car.steering, 'rackTravel_mm', 80);
M.steer = struct('degPerMm', gain, 'rackTravel_mm', rackTravel, 'maxSteer_deg', abs(gain) * rackTravel / 2);

% ---- mass / CG / static loads / wheel / aero ----
L_mm = car.geometry.wheelbase_m * 1000;
w = car.mass.frontFraction;
xCgHp = hpF.wheel.center0(1) + L_mm * (1 - w);        % hardpoint X of the CG (behind the front axle)
M.cg = [-xCgHp, 0, car.mass.cgHeight_m * 1000];
W = car.mass.total_kg * 9.81;
M.FzStatic_N = [W * w / 2, W * w / 2, W * (1 - w) / 2, W * (1 - w) / 2];
M.mu = getfield_or(car.tires, 'muyAssumed', 1.4);
M.wheel = struct('radius_mm', car.geometry.wheelRadius_m * 1000, 'width_mm', car.geometry.tireSectionWidth_m * 1000, ...
    'rim_mm', getfield_or(car.geometry, 'rimRadius_m', 0.127) * 1000);
M.wheelbase_mm = L_mm;
M.trackFront_mm = car.geometry.trackFront_m * 1000;
M.trackRear_mm = car.geometry.trackRear_m * 1000;
M.frontAxle_x = -hpF.wheel.center0(1);                 % body-frame x of the front axle
M.rearAxle_x = -hpR.wheel.center0(1);
ap = car.aero;
ClA = ap.CL * ap.A; CoP = ap.CoP_front_frac;
try
    [ClA, ~, CoP] = aeroMap(ap, getfield_or(ap, 'rideHeightFront_mm', 35), getfield_or(ap, 'rideHeightRear_mm', 45));
catch
end
M.aero = struct('ClA', ClA, 'CoP', CoP, 'rho', getfield_or(ap, 'rho_air', 1.225));
M.mass_kg = car.mass.total_kg;
M.Izz_kgm2 = getfield_or(car.mass, 'Izz_kgm2', 110);

% ---- the part catalogue: name, body, STL file candidates, mirror for the right side ----
parts = struct('name', {}, 'body', {}, 'vertices', {}, 'faces', {}, 'color', {}, 'alpha', {}, 'source', {}, 'file', {}, 'corner', {});
spec = {};   % {name, body, files, mirrorFromLeft, colour, alpha, corner}
spec(end+1, :) = {'chassis', 'chassis', {'chassis.stl'}, false, [0.36 0.38 0.44], 0.85, ''};
spec(end+1, :) = {'engine', 'chassis', {'engine.stl'}, false, [0.55 0.52 0.48], 1, ''};
spec(end+1, :) = {'front_wing', 'chassis', {'front_wing.stl'}, false, [0.30 0.55 0.90], 0.9, ''};
spec(end+1, :) = {'rear_wing', 'chassis', {'rear_wing.stl'}, false, [0.30 0.55 0.90], 0.9, ''};
for k = 1:4
    c = M.corners{k}; axn = 'front'; if k > 2, axn = 'rear'; end
    isRight = M.sgn(k) < 0;
    spec(end+1, :) = {['wheel_' c], ['wheel_' c], {['wheel_' axn '.stl'], 'wheel.stl'}, isRight, pal.tire, 1, c}; %#ok<AGROW>
    spec(end+1, :) = {['upright_' c], ['upright_' c], {['upright_' axn '.stl'], 'upright.stl'}, isRight, pal.upright, 1, c}; %#ok<AGROW>
    spec(end+1, :) = {['upper_arm_' c], ['upper_arm_' c], {['upper_arm_' axn '.stl'], 'upper_arm.stl'}, isRight, pal.upperWishbone, 1, c}; %#ok<AGROW>
    spec(end+1, :) = {['lower_arm_' c], ['lower_arm_' c], {['lower_arm_' axn '.stl'], 'lower_arm.stl'}, isRight, pal.lowerWishbone, 1, c}; %#ok<AGROW>
    spec(end+1, :) = {['tierod_' c], ['tierod_' c], {['tierod_' axn '.stl'], 'tierod.stl'}, isRight, pal.tieRod, 1, c}; %#ok<AGROW>
    if isfield(M.hp.(c), 'pushrod') && isfield(M.hp.(c), 'bellcrank') && isfield(M.hp.(c), 'damper')
        spec(end+1, :) = {['pushrod_' c], ['pushrod_' c], {['pushrod_' axn '.stl'], 'pushrod.stl'}, isRight, pal.pushrod, 1, c}; %#ok<AGROW>
        spec(end+1, :) = {['bellcrank_' c], ['bellcrank_' c], {['bellcrank_' axn '.stl'], 'bellcrank.stl'}, isRight, pal.bellcrank, 1, c}; %#ok<AGROW>
        spec(end+1, :) = {['damper_' c], ['damper_' c], {['damper_' axn '.stl'], 'damper.stl'}, isRight, pal.damper, 1, c}; %#ok<AGROW>
    end
end

nStl = 0; nPlace = 0;
for k = 1:size(spec, 1)
    name = spec{k, 1}; body = spec{k, 2}; files = spec{k, 3}; mirrorIt = spec{k, 4};
    colour = spec{k, 5}; alpha = spec{k, 6}; corner = spec{k, 7};
    V = []; F = []; src = ''; file = '';
    for j = 1:numel(files)
        f = fullfile(folder, files{j});
        if isfile(f)
            try
                TR = stlread(f);
                V = double(TR.Points) * scale; F = double(TR.ConnectivityList);
                if strcmpi(stlFrame, 'hardpoint'), [V, F] = hp2body(V, F); end
                if mirrorIt, V(:, 2) = -V(:, 2); F = F(:, [1 3 2]); end
                src = 'stl'; file = f; nStl = nStl + 1;
                break
            catch ME
                warning('cadModel:stl', 'Could not read %s (%s) - using a placeholder.', f, ME.message);
            end
        end
    end
    if isempty(V)
        if ~usePlaceholders, continue, end
        [V, F] = placeholderPart(name, body, corner, car, M);
        if isempty(V), continue, end
        [V, F] = hp2body(V, F);
        src = 'placeholder'; nPlace = nPlace + 1;
    end
    p = struct('name', name, 'body', body, 'vertices', V, 'faces', F, 'color', colour, 'alpha', alpha, ...
        'source', src, 'file', file, 'corner', corner);
    parts(end+1) = p; %#ok<AGROW>
end
M.parts = parts;
M.bodies = unique({parts.body});
M.nStl = nStl; M.nPlaceholder = nPlace;
if verbose
    fprintf('cadModel: %d STL parts from %s, %d placeholders.\n', nStl, folder, nPlace);
    for k = 1:numel(parts), fprintf('  %-16s %-12s %s\n', parts(k).name, parts(k).source, parts(k).file); end
end
end

% =========================================================================
function [V, F] = hp2body(V, F)
% hardpoint frame (X rearward) -> body frame (x forward): a reflection, so
% the face winding flips to keep the outward normals outward
V(:, 1) = -V(:, 1);
F = F(:, [1 3 2]);
end

function [V, F] = placeholderPart(name, body, corner, car, M)
% primitive stand-in for a part, in the HARDPOINT frame (hp2body is applied by the caller)
V = []; F = [];
switch name
    case 'chassis'
        ch = car.chassis;
        xF = getfield_or(ch, 'frontHoopX_mm', 50); xM = getfield_or(ch, 'mainHoopX_mm', 1350);
        hw = getfield_or(ch, 'sideHalfWidth_mm', 280);
        z0 = getfield_or(ch, 'lowerSISHeight_mm', 75); zS = getfield_or(ch, 'sisHeight_mm', 345);
        tubX = [xF - 350, xM + 350];
        [V, F] = boxMesh([mean(tubX), 0, z0 + zS/2], [tubX(2) - tubX(1), 2*hw, zS]);        % the tub
        [V, F] = addMesh(V, F, boxMesh([xF - 650, 0, z0 + 110], [600, 2*hw*0.65, 220]));      % nose / impact attenuator
        for s = [-1 1]                                                                         % hoops: legs
            [V, F] = addMesh(V, F, boxMesh([xM, s*(hw - 15), (z0 + zS + 1050)/2], [30, 30, 1050 - z0 - zS]));
            [V, F] = addMesh(V, F, boxMesh([xF + 60, s*(hw - 15), (z0 + zS + 700)/2], [30, 30, 700 - z0 - zS]));
        end
        [V, F] = addMesh(V, F, boxMesh([xM, 0, 1050], [30, 2*hw, 30]));          % main hoop top
        [V, F] = addMesh(V, F, boxMesh([xF + 60, 0, 700], [30, 2*hw, 30]));      % front hoop top
        [V, F] = addMesh(V, F, boxMesh([xM + 20, 0, 950], [250, 60, 30]));       % head-restraint hint
    case 'engine'
        p = massRow(car, 'engine', [1050 0 260]);
        [V, F] = boxMesh(p, [450 400 450]);
    case 'front_wing'
        p = massRow(car, 'front wing', [-350 0 150]);
        [V, F] = boxMesh(p, [350 1400 25]);
        for s = [-1 1], [V, F] = addMesh(V, F, boxMesh([p(1), s*700, p(3) + 60], [380, 8, 160])); end
    case 'rear_wing'
        p = massRow(car, 'rear wing', [1900 0 850]);
        [V, F] = boxMesh(p, [300 1000 30]);
        for s = [-1 1], [V, F] = addMesh(V, F, boxMesh([p(1), s*500, p(3) - 60], [360, 8, 300])); end
    otherwise
        if isempty(corner), return, end
        hp = M.hp.(corner);
        R = hp.wheel.staticRadius; halfW = hp.wheel.width / 2;
        wc = hp.wheel.center0(:)';
        sg = M.sgn(strcmp(M.corners, corner));
        n = [0 1 0] * sg;                                  % outboard spin axis at static ride
        switch body
            case ['wheel_' corner]
                [V, F] = tubeMesh(wc - halfW * n, wc + halfW * n, R, 36);                                   % tyre
                [V, F] = addMesh(V, F, tubeMesh(wc - (halfW + 3) * n, wc + (halfW + 3) * n, hp.wheel.rimRadius, 24));   % rim proud of the tyre
            case ['upright_' corner]
                [V, F] = tubeMesh(hp.upper.ballJoint0, hp.lower.ballJoint0, 12, 12);                        % kingpin body
                kp = 0.5 * (hp.upper.ballJoint0(:)' + hp.lower.ballJoint0(:)');
                [V, F] = addMesh(V, F, tubeMesh(kp, wc, 16, 12));                                           % hub stub to the wheel centre
                [V, F] = addMesh(V, F, tubeMesh(kp, hp.tie.outer0, 8, 10));                                 % steering / toe arm
            case ['upper_arm_' corner]
                P = wishboneLegPoints(hp.upper);
                [V, F] = tubeMesh(P(1, :), hp.upper.ballJoint0, 8, 12);
                [V, F] = addMesh(V, F, tubeMesh(P(2, :), hp.upper.ballJoint0, 8, 12));
            case ['lower_arm_' corner]
                P = wishboneLegPoints(hp.lower);
                [V, F] = tubeMesh(P(1, :), hp.lower.ballJoint0, 9, 12);
                [V, F] = addMesh(V, F, tubeMesh(P(2, :), hp.lower.ballJoint0, 9, 12));
                if isfield(hp, 'pushrod') && strcmp(hp.pushrod.attachedTo, 'lower')
                    [V, F] = addMesh(V, F, tubeMesh(hp.lower.ballJoint0, hp.pushrod.inboardOnArm, 7, 10));   % pushrod pickup bracket
                end
            case ['tierod_' corner]
                [V, F] = tubeMesh(hp.tie.inner0, hp.tie.outer0, 6, 10);
            case ['pushrod_' corner]
                [V, F] = tubeMesh(hp.pushrod.inboardOnArm, hp.bellcrank.pushrodArmPoint0, 6, 10);
            case ['bellcrank_' corner]
                [V, F] = tubeMesh(hp.bellcrank.pivot, hp.bellcrank.pushrodArmPoint0, 7, 10);
                [V, F] = addMesh(V, F, tubeMesh(hp.bellcrank.pivot, hp.bellcrank.damperArmPoint0, 7, 10));
                u = hp.bellcrank.axisDir(:)' / norm(hp.bellcrank.axisDir);
                [V, F] = addMesh(V, F, tubeMesh(hp.bellcrank.pivot(:)' - 20*u, hp.bellcrank.pivot(:)' + 20*u, 10, 10));   % pivot boss
            case ['damper_' corner]
                a = hp.damper.chassisPoint(:)'; b = hp.bellcrank.damperArmPoint0(:)';
                [V, F] = tubeMesh(a, a + 0.55 * (b - a), 14, 12);                                           % body (chassis end)
                [V, F] = addMesh(V, F, tubeMesh(a + 0.5 * (b - a), b, 6, 10));                              % rod (rocker end)
        end
end
end

function p = massRow(car, key, default)
% position of the first mass-table row whose name contains key (hardpoint frame, mm)
p = default;
try
    C = car.mass.components;
    for k = 1:numel(C)
        if contains(lower(C(k).name), lower(key))
            p = [C(k).x_mm, C(k).y_mm, C(k).z_mm]; return
        end
    end
catch
end
end

function [V, F] = addMesh(V, F, VF)
% append a {V, F} mesh (as returned by boxMesh / tubeMesh with one output)
V2 = VF{1}; F2 = VF{2};
F = [F; F2 + size(V, 1)];
V = [V; V2];
end

function varargout = boxMesh(c, sz)
% closed box, centre c (1x3), size sz (1x3) -> [V, F] (two outputs) or {V, F} (one)
h = sz(:)' / 2; c = c(:)';
V = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] .* h + c;
F = [1 3 2; 1 4 3; 5 6 7; 5 7 8; 1 2 6; 1 6 5; 2 3 7; 2 7 6; 3 4 8; 3 8 7; 4 1 5; 4 5 8];
if nargout <= 1, varargout = {{V, F}}; else, varargout = {V, F}; end
end

function varargout = tubeMesh(p1, p2, r, n)
% closed cylinder of radius r between two points -> [V, F] (two outputs) or {V, F} (one)
p1 = p1(:)'; p2 = p2(:)'; axv = p2 - p1; L = norm(axv);
if L < 1e-9, axv = [0 0 1]; L = 1e-3; end
Rm = alignVectorsRotationMatrix([0 0 1], axv / L);
th = linspace(0, 2*pi, n + 1)'; th(end) = [];
ring = [r * cos(th), r * sin(th), zeros(n, 1)];
V0 = [ring; ring + [0 0 L]; 0 0 0; 0 0 L];
V = (Rm * V0')' + p1;
F = zeros(4 * n, 3); m = 0;
for i = 1:n
    j = mod(i, n) + 1;
    F(m+1, :) = [i, j, n+j]; F(m+2, :) = [i, n+j, n+i];
    F(m+3, :) = [2*n+1, j, i]; F(m+4, :) = [2*n+2, n+i, n+j];
    m = m + 4;
end
if nargout <= 1, varargout = {{V, F}}; else, varargout = {V, F}; end
end
