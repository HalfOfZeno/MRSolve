function RF = mr003RealFrame(axle, hmOld, reg, opts)
%MR003REALFRAME The REAL frame r6.1 round one axle, as data for the actuation rows of evaluateActuationR (19 Nov 2026,
% solves F04G / R05B; shadow runs/_dev/hosts11). The earlier solves (F04F, R05A, R06A) ran before the frame existed: their
% tubes came from hostNodeModel (frame r3 node rules, radii of the tube family) and every tube within r + 30 mm of a pivot
% or an eye was exempt as a "host", so three actuation points ended up inside tubes of r6.1 (cadpack/tabs/tabs.md, 5.1-5.3).
%
%   RF = mr003RealFrame(axle, hmOld, reg)       axle 'front' | 'rear'; hmOld = the axle's old host model (mr003HostModel:
%                                               tab window, axial tolerance, clevis spacing, mirror-damper flag and the
%                                               BX damper-bracket window are taken from it); reg = [lo hi] 3 x 2 box of
%                                               the actuation variables (rankedActuationVariables bounds), mm
%   opts.margin   tubes farther than this from reg are dropped (default 80 mm > largest part radius 25 + clearance 17 +
%                 largest tube radius 15.875; a part sample cannot leave reg, so nothing that can matter is dropped)
% Output:
%   .T      n x 7 [ax ay az bx by bz r]: every TUBE element of r6.1 (bfeBuild(r61.Ms), classes other than 'plate' /
%           'engine') near reg, on BOTH sides, plus the mirror image (Y -> -Y) of every tube without a mirror twin (the
%           diff laterals PB-DLa / DLb-PB_, PM-DHa / DHb-PM_ and the engine mounts are not symmetric): the solve works on
%           the left corner and the right corner is its mirror image, so the left corner must clear both
%   .names  n x 1 tube names ('PB-DLa', 'DLb-PB_ (mirror image)')
%   .hm     host model for hostNodeModel / hostWindowG on the REAL frame: nodes = the r6.1 nodes (type 'fixed'), tubes =
%           the kept tubes that have a mirror twin (a bracket must find the same tube on both sides), rLo = rHi = the real
%           radius, .iT = row of .T; hosts as the reference jobs (front: rocker PU, damper BX with the 40 mm bracket;
%           rear: rocker PM, damper CU / CT / PB - PH and PB0 of the r3 model do not exist in r6.1); share = the wishbone
%           pickups on those nodes + the rear toe-link inner (on CL-PB, 25 mm ahead of PB: its clevis needs the same 28 mm)
%   .ie     intake / exhaust capsules rev G (cadpack/ie_aero/ie_revG.mat) within reach, both sides (each capsule and its
%           mirror image): struct(name, A, B, r, clr, cloud); segments A -> B of the centreline, radius r; clr = capsule
%           clearance 15 + build tolerance 2 (+ 25 heat for every exhaust part); cloud = true: A is a surface point set
%   .axleExt 12 (bolt head / nut beyond each ear), .rockerR 20 (cornerEnvelopes part radius)
if nargin < 4 || isempty(opts), opts = struct(); end
root = getfield_or(opts, 'root', 'C:\Users\yoges\Documents\FSAE_SimSuite'); mg = getfield_or(opts, 'margin', 80);
Q = load(fullfile(root, 'runs', '_dev', 'frame2', getfield_or(opts, 'frameFile', 'r6p1_final.mat'))); Ms = Q.r61.Ms; F = bfeBuild(Ms);
cls = cellstr(F.cls); nm = cellstr(F.names); keep = find(~ismember(cls(:), {'plate', 'engine'}));
A = F.X(F.E(keep, 1), :); B = F.X(F.E(keep, 2), :); r = reshape(F.D(keep), [], 1) / 2;
na = reshape(nm(F.E(keep, 1)), [], 1); nb = reshape(nm(F.E(keep, 2)), [], 1); n0 = numel(r); mir = [1 -1 1];
sym = false(n0, 1);
for k = 1:n0
    am = A(k, :) .* mir; bm = B(k, :) .* mir;
    same = (max(abs(A - am), [], 2) < 0.5 & max(abs(B - bm), [], 2) < 0.5) | (max(abs(A - bm), [], 2) < 0.5 & max(abs(B - am), [], 2) < 0.5);
    sym(k) = any(same & abs(r - r(k)) < 0.01);
end
name = strcat(na, '-', nb); ad = find(~sym);
A = [A; A(ad, :) .* mir]; B = [B; B(ad, :) .* mir]; r = [r; r(ad)]; name = [name; strcat(name(ad), ' (mirror image)')];
elig = [sym; false(numel(ad), 1)]; na = [na; na(ad)]; nb = [nb; nb(ad)];
% tubes near the actuation region
s = reshape(linspace(0, 1, 41), 1, 1, []); near = false(numel(r), 1);
for k = 1:numel(r), P = squeeze(A(k, :).' + (B(k, :) - A(k, :)).' .* s(:).').'; near(k) = min(boxDist(P, reg)) <= mg + r(k); end
kk = find(near); RF.T = [A(kk, :), B(kk, :), r(kk)]; RF.names = name(kk); RF.frame = 'r6.1 (runs/_dev/frame2/r6p1_final.mat)';
% host model on the real nodes
nodes = struct('name', nm(:).', 'type', 'fixed', 'src', '', 'a', '', 'b', '', 'v', []);
for k = 1:numel(nm), nodes(k).v = F.X(k, :); end
je = find(elig(kk)); tubes = struct('a', na(kk(je)).', 'b', nb(kk(je)).', 'rLo', 0, 'rHi', 0, 'iT', 0);
for k = 1:numel(je), tubes(k).rLo = r(kk(je(k))); tubes(k).rHi = r(kk(je(k))); tubes(k).iT = je(k); end
if strcmpi(axle, 'front')
    hosts = struct('pivot', {{'PU'}}, 'damper', {{'BX'}});
    share = struct('node', {'PU', 'PL'}, 'src', {'upper.mf', 'lower.mf'});
else
    hosts = struct('pivot', {{'PM'}}, 'damper', {{'CU', 'CT', 'PB'}});
    share = struct('node', {'PM', 'CU', 'PB', 'CL', 'PB', 'CL'}, 'src', {'upper.mr', 'upper.mf', 'lower.mr', 'lower.mf', 'tie.inner', 'tie.inner'});
end
RF.hm = struct('nodes', nodes, 'tubes', tubes, 'hosts', hosts, 'share', share, 'tab', hmOld.tab, 'axTol', hmOld.axTol, ...
    'sepMin', hmOld.sepMin, 'mirrorDamper', getfield_or(hmOld, 'mirrorDamper', false));
if isfield(hmOld, 'tabDamper'), RF.hm.tabDamper = hmOld.tabDamper; RF.hm.tabDamperNodes = hmOld.tabDamperNodes; end
RF.axleExt = 12; RF.rockerR = 20;
% intake / exhaust capsules
I = load(fullfile(root, 'runs', '_dev', 'cadpack', 'ie_aero', getfield_or(opts, 'ieFile', 'ie_revG.mat'))); ie = I.ie; bt = buildTolerance().part;
K = struct('name', {}, 'A', {}, 'B', {}, 'r', {}, 'clr', {}, 'cloud', {});
for k = 1:numel(ie)
    heat = 0; if strcmpi(ie(k).kind, 'exhaust'), heat = 25; end
    clr = ie(k).clr + bt + heat; reach = clr + 25 + ie(k).r; sfx = {'', ' (mirror image)'};
    for q = 1:2
        P = ie(k).P; if q == 2, P = P .* mir; end
        if ie(k).r == 0 && size(P, 1) > 200
            P = P(boxDist(P, reg) <= reach, :);
            if ~isempty(P), K(end + 1) = struct('name', [ie(k).name sfx{q}], 'A', P, 'B', zeros(0, 3), 'r', 0, 'clr', clr, 'cloud', true); end %#ok<AGROW>
        else
            if size(P, 1) == 1, Pa = P; Pb = P; else, Pa = P(1:end - 1, :); Pb = P(2:end, :); end
            ok = min(boxDist(Pa, reg), boxDist(Pb, reg)) <= reach + max(vecnorm(Pb - Pa, 2, 2));
            if any(ok), K(end + 1) = struct('name', [ie(k).name sfx{q}], 'A', Pa(ok, :), 'B', Pb(ok, :), 'r', ie(k).r, 'clr', clr, 'cloud', false); end %#ok<AGROW>
        end
    end
end
RF.ie = K; RF.ieFile = 'runs/_dev/cadpack/ie_aero/ie_revG.mat';
end

function d = boxDist(P, B)
% distance from points P (n x 3) to the axis-aligned box B = [lo hi] (3 x 2); 0 inside
d = sqrt(sum(max(max(B(:, 1).' - P, P - B(:, 2).'), 0).^2, 2));
end
