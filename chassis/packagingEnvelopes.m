function [P, info] = packagingEnvelopes(S, car, opts)
%PACKAGINGENVELOPES Oversized keep-out envelopes for the parts still to be designed / bought (4 Nov 2026, MR003):
% fuel cell, radiator (+ fan), electrics (battery + ECU + fuse box) and the exhaust muffler. Each envelope is placed at the
% collision-free position closest to its mass-table CoM (so the CG assumptions in carMR003 stay as close as possible),
% clear of the engine and diff clouds (team STEP), every frame tube (beam-FE topology), the rear suspension links, the
% half shafts, the chain run and the previously placed envelopes by opts.clearance (team 15 mm).
%   P    table: name, size_mm, centre, lo, hi, comMassTable, shift_mm, region, note
%   info voxel grid / obstacle details
if nargin < 3, opts = struct(); end
cl = getfield_or(opts, 'clearance', 15); h = getfield_or(opts, 'voxel', 10);
mt = getfield_or(opts, 'massTable', []);
com = @(pat, dflt) comOf(mt, pat, dflt);
% sizes (mm, X x Y x Z) incl. 20 mm oversize per side; see the notes for the basis
% inner volume options per part (mm, X x Y x Z, same volume, different aspect) + 20 mm oversize per side; the placement
% takes the option and position closest to the mass-table CoM
o = 40;
items = {
 'fuel cell', [[250 200 150; 350 150 145; 420 120 150; 300 240 105; 200 250 150; 450 110 152] + o; [300 90 280; 350 90 240; 400 80 235; 280 95 285] + 20], com('Fuel', [1292.3 0 151.0]), 'behindFirewall', ...
   'sim Endurance fuel 4.1 L (scoring/fuelModelSI) +50% margin +10% ullage = 6.8 L -> 7.5 L inner; behind the firewall, <= Z 450; box options +20/side, side-of-engine tank options +10/side (the free gap beside the CBR600 is ~110 mm)'
 'radiator',  [300 110 280; 280 110 300; 340 110 250] + o, com('Radiator', [1391.5 250.5 202.7]), 'sidePod', ...
   'single-core FSAE radiator ~300 x 250 x 32 core + ~70 fan/shroud; side pod, plane X-Z'
 'electrics', [250 200 150; 300 150 170; 350 130 170; 200 160 240] + o, com('Electrics', [1459.2 10.9 121.7]), 'sidePodOut', ...
   'LiFePO4 battery ~150 x 90 x 130 + MaxxECU ~160 x 110 x 40 + fuse / relay box'
 'muffler',   [400 130 130] + o, com('Exhaust', [1419.7 0 200.7]), 'rear', ...
   'muffler ~D130 x 400; outlet <= 450 mm behind the rear axle and <= 600 mm above ground (FSAE IC.6 / FS CV 3.2 style limits - check)'};
% ---- voxel grid --------------------------------------------------------------------------------------------------
gx = 500:h:2100; gy = -560:h:560; gz = 40:h:760;
occ = false(numel(gx), numel(gy), numel(gz));
mark = @(o, Q) markPts(o, Q, gx, gy, gz);
E = partGeometry(S, 'engine'); D = partGeometry(S, 'diff');
occ = mark(occ, [E; D]);
T = frameTorsionFE(S); Ed = T.E(:, 1:2); tubes = zeros(0, 3);
for k = 1:size(Ed, 1), tubes = [tubes; segPts(T.X(Ed(k, 1), :), T.X(Ed(k, 2), :), 4)]; end %#ok<AGROW>
links = zeros(0, 3);
hp = car.geometry.hpRear; L = linkSegs(hp);
for k = 1:size(L, 1), a = L(k, 1:3); b = L(k, 4:6); q = segPts(a, b, 4); links = [links; q; q .* [1 -1 1]]; end %#ok<AGROW>
for sY = [1 -1], links = [links; segPts([S.diff.x, sY * 140, S.diff.z], [S.L, sY * S.rearWheelY, S.diff.z], 4)]; end   % half shafts %#ok<AGROW>
spr = S.engine.spr(:).'; rR = S.chain.odR / 2; rF = S.chain.odF / 2; yc = spr(2);   % chain run: sprocket ODs, chain plane Y
chain = boxPts([spr(1) - rF, yc - 20, min(spr(3) - rF, S.diff.z - rR)], [S.diff.x + rR, yc + 20, max(spr(3) + rF, S.diff.z + rR)], 5);
occ = mark(occ, [tubes; links; chain]);
% dilate: clearance + the tube / link radius (tubes 12.7, links ~ 9.5 rod ends)
k = ceil((cl + S.tubeR) / h); occ = convn(double(occ), ones(2 * k + 1, 2 * k + 1, 2 * k + 1), 'same') > 0;
% ---- place each item --------------------------------------------------------------------------------------------
rows = cell(0, 9); placed = occ;
for i = 1:size(items, 1)
    nm = items{i, 1}; SZ = items{i, 2}; c0 = items{i, 3}; reg = items{i, 4};
    I = cumsum(cumsum(cumsum(double(placed), 1), 2), 3);
    [cx, cy, cz] = ndgrid(gx, gy, gz);
    best = struct('d', inf);
    for q = 1:size(SZ, 1)
        n = ceil(SZ(q, :) / h); sz = n * h;   % box size in voxels
        ok = boxFree(I, n);                   % lower-corner voxels where the box is free
        [ix, iy, iz] = ind2sub(size(ok), find(ok));
        C = [reshape(gx(ix), [], 1), reshape(gy(iy), [], 1), reshape(gz(iz), [], 1)] + sz / 2 - h / 2;
        C = C(regionOK(C, sz, reg, S, cl), :);
        if isempty(C), continue, end
        [d2, j] = min(sum((C - c0).^2, 2));
        if sqrt(d2) < best.d, best = struct('d', sqrt(d2), 'c', C(j, :), 'sz', sz); end
    end
    if ~isfinite(best.d)
        rows(end + 1, :) = {nm, SZ(1, :), nan(1, 3), nan(1, 3), nan(1, 3), c0, NaN, reg, ['NO FREE SPACE - ' items{i, 5}]}; %#ok<AGROW>
        continue
    end
    dmin = best.d; sz = best.sz; lo = best.c - sz / 2; hi = best.c + sz / 2;
    rows(end + 1, :) = {nm, sz, best.c, lo, hi, c0, dmin, reg, items{i, 5}}; %#ok<AGROW>
    % block it for the next items (+ clearance)
    m = cx >= lo(1) - cl & cx <= hi(1) + cl & cy >= lo(2) - cl & cy <= hi(2) + cl & cz >= lo(3) - cl & cz <= hi(3) + cl;
    placed = placed | m;
end
P = cell2table(rows, 'VariableNames', {'name', 'size_mm', 'centre', 'lo', 'hi', 'comMassTable', 'shift_mm', 'region', 'note'});
% free space behind the firewall, inside the rails, below Z 450 (for a shaped fuel cell): per-X-slice free area
[cx, cy, cz] = ndgrid(gx, gy, gz);
yR = S.mh.y + (S.post.y - S.mh.y) * (min(max(cx, S.mh.x), S.post.x) - S.mh.x) / (S.post.x - S.mh.x) - S.tubeR - cl;
reg = cx >= S.mhX(cz) + S.tubeR + cl & abs(cy) <= yR & cz <= 450 & cz >= S.sisLoZ & cx <= S.post.x;
free = reg & ~placed;
info = struct('gx', gx, 'gy', gy, 'gz', gz, 'clearance', cl, 'nEngine', size(E, 1), ...
    'freeBehindFW_L', nnz(free) * h^3 / 1e6, 'freeMask', free);
end

function c = comOf(mt, pat, dflt)
c = dflt;
if istable(mt), r = find(contains(mt.name, pat), 1); if ~isempty(r), c = [mt.x_mm(r), mt.y_mm(r), mt.z_mm(r)]; end, end
end

function o = markPts(o, Q, gx, gy, gz)
h = gx(2) - gx(1);
ix = round((Q(:, 1) - gx(1)) / h) + 1; iy = round((Q(:, 2) - gy(1)) / h) + 1; iz = round((Q(:, 3) - gz(1)) / h) + 1;
in = ix >= 1 & ix <= numel(gx) & iy >= 1 & iy <= numel(gy) & iz >= 1 & iz <= numel(gz);
o(sub2ind(size(o), ix(in), iy(in), iz(in))) = true;
end

function Q = segPts(a, b, step)
n = max(2, ceil(norm(b - a) / step) + 1); t = linspace(0, 1, n).'; Q = a + t .* (b - a);
end

function Q = boxPts(lo, hi, step)
[x, y, z] = ndgrid(lo(1):step:hi(1), lo(2):step:hi(2), lo(3):step:hi(3)); Q = [x(:), y(:), z(:)];
end

function L = linkSegs(hp)
% rear corner links as [a b] rows, from the suite's hardpoint struct (left corner)
L = zeros(0, 6); g = @(s, f) getfieldPath(hp, s, f);
for w = {'upper', 'lower'}
    bj = g(w{1}, 'ballJoint0'); lp = g(w{1}, 'legPoints');
    if ~isempty(bj) && ~isempty(lp), for k = 1:size(lp, 1), L(end + 1, :) = [bj, lp(k, :)]; end, end %#ok<AGROW>
end
ti = g('tie', 'inner0'); to = g('tie', 'outer0'); if ~isempty(ti) && ~isempty(to), L(end + 1, :) = [ti, to]; end
po = g('pushrod', 'inboardOnArm'); pr = g('bellcrank', 'pushrodArmPoint0'); if ~isempty(po) && ~isempty(pr), L(end + 1, :) = [po, pr]; end
da = g('bellcrank', 'damperArmPoint0'); dc = g('damper', 'chassisPoint'); if ~isempty(da) && ~isempty(dc), L(end + 1, :) = [da, dc]; end
end

function v = getfieldPath(s, a, b)
v = [];
if isfield(s, a) && isfield(s.(a), b), v = s.(a).(b); v = v(:, 1:3); if size(v, 2) ~= 3, v = []; end, end
end

function ok = boxFree(I, n)
% all lower-corner positions where an n(1) x n(2) x n(3) voxel box contains no occupied voxel (summed-volume table I)
[a, b, c] = size(I); ok = false(a, b, c);
if any(n > [a b c]), return, end
P = zeros(a + 1, b + 1, c + 1); P(2:end, 2:end, 2:end) = I;
i = 1:(a - n(1) + 1); j = 1:(b - n(2) + 1); k = 1:(c - n(3) + 1);
s = P(i + n(1), j + n(2), k + n(3)) - P(i, j + n(2), k + n(3)) - P(i + n(1), j, k + n(3)) - P(i + n(1), j + n(2), k) ...
  + P(i, j, k + n(3)) + P(i, j + n(2), k) + P(i + n(1), j, k) - P(i, j, k);
ok(i, j, k) = s == 0;
end

function keep = regionOK(C, sz, reg, S, cl)
lo = C - sz / 2; hi = C + sz / 2;
behindFW = lo(:, 1) >= max(S.mhX(lo(:, 3)), S.mhX(hi(:, 3))) + S.tubeR + cl;   % behind the Main Hoop / firewall plane
yRail = @(x) S.mh.y + (S.post.y - S.mh.y) * (min(max(x, S.mh.x), S.post.x) - S.mh.x) / (S.post.x - S.mh.x);
inRails = max(abs(lo(:, 2)), abs(hi(:, 2))) <= min(yRail(lo(:, 1)), yRail(hi(:, 1))) - S.tubeR - cl;
ground = lo(:, 3) >= S.sisLoZ;                                  % not below the frame bottom
pod = max(abs(lo(:, 2)), abs(hi(:, 2))) <= 480 & lo(:, 1) >= S.fh.x & hi(:, 3) <= 500;   % side pod: aft of the FH, inside the track, low
cockpit = hi(:, 1) > S.fh.x & lo(:, 1) < S.mh.x + S.tubeR & min(abs(lo(:, 2)), abs(hi(:, 2))) < S.mh.y & sign(lo(:, 2)) == sign(hi(:, 2)) & false;
switch reg
    case 'behindFirewall', keep = behindFW & inRails & ground & hi(:, 1) <= S.post.x + S.tubeR & hi(:, 3) <= 450;   % low: CG, inside the side structure height
    case 'sidePod',        keep = pod & ground;
    case 'sidePodOut',     keep = pod & ground & min(abs(lo(:, 2)), abs(hi(:, 2))) >= max(S.fh.y, S.bh.y) + S.tubeR + cl & sign(lo(:, 2)) == sign(hi(:, 2)) & hi(:, 1) <= S.mh.x;
    case 'outsideCockpit', keep = ((behindFW & inRails & hi(:, 1) <= S.post.x + S.tubeR) | (pod & min(abs(lo(:, 2)), abs(hi(:, 2))) >= S.mh.y + S.tubeR + cl)) & ground & ~cockpit & hi(:, 3) <= 450;
    case 'rear',           keep = behindFW & max(abs(lo(:, 2)), abs(hi(:, 2))) <= 480 & ground & hi(:, 3) <= 640 & hi(:, 1) <= S.L + 450;
    otherwise,             keep = true(size(C, 1), 1);
end
end
