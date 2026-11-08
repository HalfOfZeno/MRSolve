% dev_mr004_tray_layout (4 Nov 2026): MR004 pass-2 layout - the pedal box sits on a PEDAL TRAY, two front-bay floor
% laterals at the FLFAI and FUFAI post feet (the frame FE: without a lateral there the front-leg pickups' lateral load bent
% the lower FBHS at ratio 1.9 in max braking; with the laterals the front bay passes and the frame is ~3.5 kg lighter).
% The pedal-box envelopes rise by dz so their floor is the tray (lateral top + 3 mm plate); the posts are held behind the
% X where the rail is low enough (carMR004 variant 'tray'). Writes reports/MR003/MR004tray_layout.mat.
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003');
L = load(fullfile(o3, 'MR003_layout.mat')); S = L.S;
zRail = @(x) S.bh.z0 + (S.fh.baseZ - S.bh.z0) * (x - S.bh.x) / (S.fh.x - S.bh.x);
G = load(fullfile(root, 'reports', 'MR004', 'MR004_geometry.mat'));          % the MR004 v1 pick: its front-leg post X
xPosts = [G.hpFront.lower.legPoints(1, 1), G.hpFront.upper.legPoints(1, 1)];
zTray = max(zRail(xPosts)) + S.tubeR + 3;                                    % lateral top + 3 mm tray plate
dz = max(zTray - S.pedalEnv(3, 1), 0);
xCrit = S.bh.x + (zTray - S.tubeR - 3 - S.bh.z0) * (S.fh.x - S.bh.x) / (S.fh.baseZ - S.bh.z0);   % rail low enough behind it
% vertical extent: the floor is now KNOWN (the tray), so the vertical oversize drops from 20 mm to 5 mm (pedal-pad travel /
% hardware); plan-view oversize stays 20 mm. Heights from the supplier drawing: 230 overall, 112 MC housing.
pb = carMR003().brakes.pedalBox_mm; ov = 5;
S.pedalEnv(3, :) = [zTray, zTray + pb.height + ov];
if isfield(S, 'pedalEnvPedal'), S.pedalEnvPedal(3, :) = [zTray, zTray + pb.height + ov]; end
if isfield(S, 'pedalEnvMC'), S.pedalEnvMC(3, :) = [zTray, zTray + pb.mcHousingHeight + ov]; end
S.pedalTray = struct('dz', dz, 'zTray', zTray, 'xMin', xCrit, 'note', 'pedal box on floor laterals at the FLFAI / FUFAI post feet');
L.S = S;
save(fullfile(o3, 'MR004tray_layout.mat'), '-struct', 'L');
fprintf('pedal tray: posts X %s, tray Z %.1f (floor +%.1f mm), envelope Z %s, posts held at X >= %.1f\n', mat2str(xPosts, 4), zTray, dz, mat2str(S.pedalEnv(3, :), 4), xCrit);
