function E = cornerEnvelopes(car, opts)
%CORNERENVELOPES Swept envelopes of the moving suspension parts (16 Nov 2026: intake / exhaust request D6, aero request
% F2): every link of both corners at every pose (wheel travel x rack for the front, travel for the rear), as capsule
% segments a -> b with a radius, plus the tyre and the rear half shaft. Left corners are solved; the right side is the
% mirror (Y -> -Y), written explicitly.
%
%   E = cornerEnvelopes(car)                 car with Step 7 hardpoints (out.car of stageCorners)
%   E = cornerEnvelopes(car, opts)
%     opts.travel_mm   [rebound jounce] wheel travel (default [-30 30], FS T 2.5.1 reserve) ; opts.step_mm 5
%     opts.rackSteps   rack positions across +-rack travel for the front (default 5)
%     opts.r           link capsule radii, mm: struct arm 9.5 (5/8" tube + rod-end body), tie 9.5, pushrod 9.5,
%                      damper 25 (TTX25 body), rocker 20, upright 45 (body round the ball joints), halfShaft 15,
%                      cvBoot 45
%     opts.diffFlange  [x y z] left inboard CV centre (default: car.chassis / the Step 6 halfShaft inboard point)
%     opts.file        write a CSV (columns: corner, side, part, pose, travel_mm, rack_mm, ax, ay, az, bx, by, bz, r_mm)
%   E  table with the same columns (one row per capsule segment per pose)
% Tyre: a ring of 12 capsules round the tread at the loaded radius (the tyre's outer edge), per pose.
% Teaching note: a static hardpoint drawing hides the volume a link sweeps; the clash that matters (a wishbone into the
% undertray tunnel roof, the exhaust under a half shaft at full droop) happens at an extreme pose, so the envelope is
% the union over every pose the car can reach, not the static picture.
if nargin < 2 || isempty(opts), opts = struct(); end
car = carDerive(car); vp = carToVp(car); rp = rankedParams(car, vp);
[hpF, hpR] = carHardpoints(car);
tr = getfield_or(opts, 'travel_mm', [-30 30]); st = getfield_or(opts, 'step_mm', 5);
z = (tr(1):st:tr(2))'; if ~any(z == 0), z = sort([z; 0]); end
rr = struct('arm', 9.5, 'tie', 9.5, 'pushrod', 9.5, 'damper', 25, 'rocker', 20, 'upright', 45, 'halfShaft', 15, 'cvBoot', 45);
ro = getfield_or(opts, 'r', struct()); f = fieldnames(ro); for k = 1:numel(f), rr.(f{k}) = ro.(f{k}); end
nR = getfield_or(opts, 'rackSteps', 5); rk = linspace(-rp.rackTravel / 2, rp.rackTravel / 2, nR)';
rows = cell(0, 13);
for ax = {'front', 'rear'}
    if strcmp(ax{1}, 'front'), hp = hpF; racks = rk; else, hp = hpR; racks = 0; end
    c = hpToCorner(hp, rp, ax{1});
    pose = solveTravelR(c, z, racks);
    nP = numel(pose.thetaL);
    for p = 1:nP
        if ~pose.valid(p), continue, end
        tv = pose.targetTravel(p); rkv = pose.rack(p);
        seg = {'lowerFront', c.lower.mf, pose.LBJ(p, :), rr.arm; 'lowerRear', c.lower.mr, pose.LBJ(p, :), rr.arm; ...
               'upperFront', c.upper.mf, pose.UBJ(p, :), rr.arm; 'upperRear', c.upper.mr, pose.UBJ(p, :), rr.arm; ...
               'tieRod', pose.TRI(p, :), pose.TRO(p, :), rr.tie; 'upright', pose.LBJ(p, :), pose.UBJ(p, :), rr.upright};
        if isfield(pose, 'PO') && all(isfinite(pose.PO(p, :)))
            seg = [seg; {'pushrod', pose.PO(p, :), pose.RP(p, :), rr.pushrod; 'damper', pose.RD(p, :), c.damper.chassis, rr.damper; ...
                         'rockerArmP', (c.rocker.p1 + c.rocker.p2) / 2, pose.RP(p, :), rr.rocker; 'rockerArmD', (c.rocker.p1 + c.rocker.p2) / 2, pose.RD(p, :), rr.rocker}]; %#ok<AGROW>
        end
        % tyre: 12 chords round the tread circle at the loaded radius, in the wheel plane
        sp = pose.spin(p, :) / norm(pose.spin(p, :)); e1 = cross(sp, [0 0 1]); e1 = e1 / norm(e1); e2 = cross(sp, e1);
        R = c.wheel.radius; ang = (0:12) * 2 * pi / 12; W = c.wheel.width;
        for side = [-1 1]
            Pc = pose.WC(p, :) + side * W / 2 * sp;
            for q = 1:12
                a = Pc + R * (cos(ang(q)) * e1 + sin(ang(q)) * e2); b = Pc + R * (cos(ang(q + 1)) * e1 + sin(ang(q + 1)) * e2);
                seg(end + 1, :) = {sprintf('tyreEdge%+d', side), a, b, 0}; %#ok<AGROW>
            end
        end
        if strcmp(ax{1}, 'rear')
            pIn = getfield_or(opts, 'diffFlange', []);
            if isempty(pIn), pIn = hp.driveshaft.inboardPoint(:)'; end
            seg(end + 1, :) = {'halfShaft', pIn, pose.WC(p, :), rr.halfShaft}; %#ok<AGROW>
            seg(end + 1, :) = {'cvBootInboard', pIn, pIn + 0.12 * (pose.WC(p, :) - pIn), rr.cvBoot}; %#ok<AGROW>
        end
        for k = 1:size(seg, 1)
            a = seg{k, 2}(:)'; b = seg{k, 3}(:)';
            rows(end + 1, :) = {ax{1}, 'L', seg{k, 1}, p, tv, rkv, a(1), a(2), a(3), b(1), b(2), b(3), seg{k, 4}}; %#ok<AGROW>
            rows(end + 1, :) = {ax{1}, 'R', seg{k, 1}, p, tv, -rkv, a(1), -a(2), a(3), b(1), -b(2), b(3), seg{k, 4}}; %#ok<AGROW>
        end
    end
end
E = cell2table(rows, 'VariableNames', {'corner', 'side', 'part', 'pose', 'travel_mm', 'rack_mm', 'ax', 'ay', 'az', 'bx', 'by', 'bz', 'r_mm'});
if isfield(opts, 'file') && ~isempty(opts.file), writetable(E, opts.file); end
end
