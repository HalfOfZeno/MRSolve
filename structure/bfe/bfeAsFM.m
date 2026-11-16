function FM = bfeAsFM(F, S, car, opts)
%BFEASFM The rebuilt beam FE (bfeBuild) through the frameMacroModel interface that structure/frameLoadCasesFE.m reads
% (16 Nov 2026), so the existing load cases - the suspension's own (lap-sim peak lateral / braking / traction /
% combined, 3 g bump, curb strike; every corner, mirrored), the chain pull between the engine lugs and the diff carriers,
% the car's masses for inertia relief - drive the new FE unchanged.
%
%   FM = bfeAsFM(F, S, car)          F = bfeBuild(model), S = frameStations, car = the car (its corners)
%   FM = bfeAsFM(F, S, car, opts)    opts.map: struct pickupName -> frame node name (overrides nearest-node)
%   FM.X                frame nodes (= F.X)
%   FM.loadNode.(p)     node index each chassis load enters at; FM.loadPoint.(p) the load point itself, so the load-case
%                       builder adds the tab-offset moment (arm x F) at the node. p = FUFAI_L, FURAI_R, ..., RTLI_L, RBCP_R,
%                       RDCP_L, ENG_A..ENG_D, DIFF_L / DIFF_R
%   FM.nodeDist.(p)     pickup -> node distance (mm): the r1 node rule wants the tab foot within one OD of a node, i.e.
%                       distance <= r + tab (23) + OD; FM.offNode lists the pickups that break it
%   FM.V                station values frameLoadCasesFE's chain / driver lumping reads
% The engine lugs: the CBR600RR bosses (EngineMounting.STEP, ENG_A..D of the MR002F variables) posed with the Step 6
% engine pose (chassis/partGeometry's transform); until the member logic gives each boss its own node pair they enter
% at the nearest frame node (flagged). Diff carriers: the post nodes PB / PM (r1 rule).
if nargin < 4 || isempty(opts), opts = struct(); end
[hpF, hpR] = carHardpoints(car);
pk = struct();
pk.FUFAI = hpF.upper.legPoints(1, :); pk.FURAI = hpF.upper.legPoints(2, :);
pk.FLFAI = hpF.lower.legPoints(1, :); pk.FLRAI = hpF.lower.legPoints(2, :);
pk.TRI = hpF.tie.inner0(:)'; pk.FBCP = hpF.bellcrank.pivot(:)'; pk.FDCP = hpF.damper.chassisPoint(:)';
pk.RUFAI = hpR.upper.legPoints(1, :); pk.RURAI = hpR.upper.legPoints(2, :);
pk.RLFAI = hpR.lower.legPoints(1, :); pk.RLRAI = hpR.lower.legPoints(2, :);
pk.RTLI = hpR.tie.inner0(:)'; pk.RBCP = hpR.bellcrank.pivot(:)'; pk.RDCP = hpR.damper.chassisPoint(:)';
% engine bosses: STEP-frame boss centres (from the MR002F CAD mounts, tests/chassis/test_engineOrientation) posed as
% partGeometry poses the engine cloud
B0 = [529.46 539.3 -51; 891.46 546.6 -44.5; 790.96 865.5 88.1; 641.96 865.5 88.1];
dX = getfield_or(S, 'engineShift', 0);
G = [B0(:, 2) + 730.0 + dX, -(715.16 - B0(:, 1)), B0(:, 3) + 425.0];
if isfield(S, 'enginePose')
    ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); s = sind(ep.th_deg);
    dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2); G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
end
eng = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'};
mp = getfield_or(opts, 'map', struct());
FM.X = F.X; FM.loadNode = struct(); FM.loadPoint = struct(); FM.nodeDist = struct(); FM.offNode = {};
tabMax = 23; od = max(F.D);
put = @(name, p, sideSign) attach(name, p, sideSign);
fn = fieldnames(pk);
for k = 1:numel(fn)
    for sd = [1 -1]
        p = pk.(fn{k}); p(2) = sd * abs(p(2)); tag = '_L'; if sd < 0, tag = '_R'; end
        put([fn{k} tag], p, sd);
    end
end
for k = 1:4, put(eng{k}, G(k, :), sign(G(k, 2)) + (G(k, 2) == 0)); end
% diff carriers: the post nodes (r1: plates to PB / PM), left and right
FM.loadNode.DIFF_L = F.id.PB; FM.loadNode.DIFF_R = F.id.PB_; FM.loadPoint.DIFF_L = F.X(F.id.PB, :); FM.loadPoint.DIFF_R = F.X(F.id.PB_, :);
if isfield(F.id, 'PM'), FM.loadNode.DIFFU_L = F.id.PM; FM.loadNode.DIFFU_R = F.id.PM_; FM.loadPoint.DIFFU_L = F.X(F.id.PM, :); FM.loadPoint.DIFFU_R = F.X(F.id.PM_, :); end
% station values for the chain and the driver lumping (frameLoadCasesFE>addChain / lumpedMasses)
V = struct();
V.RWC_Z = getfield_or(S, 'rearWheelZ', 255);
V.SPR_X = S.engine.spr(1); V.SPR_Y = S.engine.spr(2); V.SPR_Z = S.engine.spr(3);
V.DIFF_X = S.diff.x; V.DIFF_Z = S.diff.z;
V.MH_X = S.mh.x; V.MH_Y = S.mh.y; V.MH_BASE_Z = S.mh.baseZ; V.MH_LEAN = S.mh.lean; V.MH_ZTAPER = 660;
V.SIS_LO_Z = S.sisLoZ; V.FLOOR_X1 = 800; V.FLOOR_X2 = 960;
FM.V = V;

    function attach(name, p, sideSign)
        if isfield(mp, name), n = F.id.(mp.(name));
        else
            cand = find(sign(F.X(:, 2)) == sideSign | abs(F.X(:, 2)) < 1);
            [~, j] = min(vecnorm(F.X(cand, :) - p, 2, 2)); n = cand(j);
        end
        FM.loadNode.(name) = n; FM.loadPoint.(name) = p; dd = norm(F.X(n, :) - p); FM.nodeDist.(name) = dd;
        if dd > od / 2 + tabMax + od, FM.offNode{end + 1} = sprintf('%s %.0f mm from node %s', name, dd, F.names{n}); end
    end
end
