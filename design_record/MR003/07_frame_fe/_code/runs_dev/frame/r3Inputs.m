function I = r3Inputs(layoutCache, rearCache, frontCache)
%R3INPUTS Stations + corner hardpoints + posed engine cloud + IE rev C capsules for the r3 frame (frame workstream).
% Defaults (17 Nov 2026): stations = lmopt17 (run 20261116T195207_7bd130), rear = s7b on lmopt17 (run
% 20261116T211240_7b1195), front = the Step 7 front solved on lmopt15 (cache ea05..., FH X 144.72 = lmopt17's FH X;
% placeholder until s7f lands - MR002G's front sits on an FH at X 416 and cannot attach to these stations).
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
if nargin < 1 || isempty(layoutCache), layoutCache = fullfile(root, 'runs', '_cache', 'layoutMass', 'cece3e41fb64f243.mat'); end
if nargin < 2 || isempty(rearCache), rearCache = fullfile(root, 'runs', '_cache', 'corners', '096b098d180803da.mat'); end
if nargin < 3 || isempty(frontCache), frontCache = fullfile(root, 'runs', '_cache', 'corners', 'ea05c826a3ec8f95.mat'); end
L = load(layoutCache, 'out'); I.S12 = L.out.S; I.v = L.out.stations.v;
% 17 Nov (core): Step 6 built the stations with frameBaseMR002E's 1" tube maths (tubeR 12.7). The frame is the 1.25" family
% (r 15.875, cockpit +3.175 per side), so rebuild them at the same v: USIS, MH half-width, harness bar and bulkhead move ~3 mm.
B = frameBaseMR002E(); B.tubeR = 15.875; B.tubeOD = 31.75; B.fh.y = B.fh.y + 3.175;
BT = buildTolerance(); ir = find(cellfun(@(k) ~isempty(regexp('FS T 3.20.1 | Pedal box', k, 'once')), BT.rows(:, 1)), 1);
B.pedalBox = struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20, 'clearance', BT.rows{ir, 2});
I.S = frameStations(B, I.v); I.B = B;
R = load(rearCache, 'out'); I.hpR = R.out.hp.rear;
Fq = load(frontCache, 'out'); I.hpF = Fq.out.hp.front;
I.cloud = partGeometry(I.S, 'engine');
I.ie = ieEnvelopesRevB(I.S, struct('file', fullfile(root, 'data', 'car', 'MR003', 'MR003_ie_capsules_revC.csv')));
I.src = struct('layout', layoutCache, 'rear', rearCache, 'front', frontCache);
% rear keep-outs (frame members need 15 + 2 mm): diff cloud (team CAD DVT-DIFF-A-1), driven sprocket disk and the chain
% belt on the chain line (S.chain, countershaft from S.engine.spr), half shafts over +-30 mm travel (shaft r 15, boot r 45)
S = I.S; ko = struct('name', {}, 'P', {}, 'r', {});
ko(end+1) = struct('name', 'diff (DVT-DIFF-A-1)', 'P', partGeometry(S, 'diff'), 'r', 0);
yc = S.engine.spr(2); xc = S.diff.x; zc = S.diff.z; R2 = S.chain.odR / 2; R1 = S.chain.odF / 2;
[rr, tt] = meshgrid(0:8:R2, 0:4:356); ko(end+1) = struct('name', 'driven sprocket', 'P', [xc + rr(:) .* cosd(tt(:)), yc + 0 * rr(:), zc + rr(:) .* sind(tt(:))], 'r', 5);
th = (0:3:357)'; Q = [S.engine.spr(1) + R1 * cosd(th), S.engine.spr(3) + R1 * sind(th); xc + R2 * cosd(th), zc + R2 * sind(th)];
k = convhull(Q(:, 1), Q(:, 2)); B = zeros(0, 2);
for j = 1:numel(k) - 1, a = Q(k(j), :); b = Q(k(j + 1), :); n = max(2, ceil(norm(b - a) / 5)); B = [B; a + linspace(0, 1, n)' .* (b - a)]; end %#ok<AGROW>
ko(end+1) = struct('name', 'chain belt', 'P', [B(:, 1), yc + 0 * B(:, 1), B(:, 2)], 'r', 8);
for sd = [1 -1]
    yi = 149; if sd < 0, yi = -191; end            % inboard CVs 25 mm outboard of the output flanges (+124 / -166)
    for dz = [-30 0 30]
        a = [xc yi zc]; b = [1550 sd * 605 255.8 + dz]; n = ceil(norm(b - a) / 10) + 1; P = a + linspace(0, 1, n)' .* (b - a);
        d = vecnorm(P - a, 2, 2);
        ko(end+1) = struct('name', sprintf('half shaft %s %+d', ternaryS(sd > 0, 'L', 'R'), dz), 'P', P(d > 80, :), 'r', 15); %#ok<AGROW>
        ko(end+1) = struct('name', sprintf('CV boot %s %+d', ternaryS(sd > 0, 'L', 'R'), dz), 'P', P(d <= 80, :), 'r', 45); %#ok<AGROW>
    end
end
I.rearKO = ko;
end

function s = ternaryS(c, a, b), if c, s = a; else, s = b; end
end
