function [K, info] = mr003KeepOuts(S, opts)
%MR003KEEPOUTS Rear actuation keep-outs as real shapes (17 Nov 2026, MR003 R03A; shadow runs/_dev/hosts2). Replaces the
% engine and diff BOXES (posed engine box; diff Y +-150 x sprocket OD) with surface point sets, each inflated by r:
%   diff        partGeometry(S, 'diff'): the team CAD DVT-DIFF-A-1 cloud, posed (r 0)
%   sprocket    driven sprocket disc, OD S.chain.odR on the chain line S.engine.spr(2), 8 mm grid (r 5: half the plate
%               + chain side plate, as runs/_dev/frame/r3Inputs)
%   chain       the belt hull countershaft -> diff, 5 mm steps (r 8, r3Inputs' chain allowance)
%   engine      partGeometry(S, 'engine'): the posed CBR600RR STEP cloud, region X > opts.xMin (r 0)
% Points are thinned to a 4 mm voxel grid (each voxel keeps one point: <= 2 mm position error, inside the 17 mm clearance).
if nargin < 2, opts = struct(); end
xMin = getfield_or(opts, 'xMin', 1250); vox = getfield_or(opts, 'voxel', 4);
K = struct('name', {}, 'P', {}, 'r', {});
D = partGeometry(S, 'diff'); K(end + 1) = struct('name', 'diff DVT-DIFF-A-1', 'P', thin(D, vox), 'r', 0);
yc = S.engine.spr(2); xc = S.diff.x; zc = S.diff.z; R2 = S.chain.odR / 2; R1 = S.chain.odF / 2;
[rr, tt] = meshgrid(0:8:R2, 0:4:356); K(end + 1) = struct('name', 'driven sprocket', 'P', [xc + rr(:) .* cosd(tt(:)), yc + 0 * rr(:), zc + rr(:) .* sind(tt(:))], 'r', 5);
th = (0:3:357).'; Q = [S.engine.spr(1) + R1 * cosd(th), S.engine.spr(3) + R1 * sind(th); xc + R2 * cosd(th), zc + R2 * sind(th)];
k = convhull(Q(:, 1), Q(:, 2)); B = zeros(0, 2);
for j = 1:numel(k) - 1, a = Q(k(j), :); b = Q(k(j + 1), :); n = max(2, ceil(norm(b - a) / 5)); B = [B; a + linspace(0, 1, n).' .* (b - a)]; end %#ok<AGROW>
K(end + 1) = struct('name', 'chain belt', 'P', [B(:, 1), yc + 0 * B(:, 1), B(:, 2)], 'r', 8);
E = partGeometry(S, 'engine'); E = E(E(:, 1) > xMin, :); K(end + 1) = struct('name', 'engine CBR600RR', 'P', thin(E, vox), 'r', 0);
info = struct('nPoints', arrayfun(@(q) size(q.P, 1), K), 'voxel', vox, 'xMin', xMin);
end
function P = thin(P, v), [~, i] = unique(round(P / v), 'rows'); P = P(i, :); end
