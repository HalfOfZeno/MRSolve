function [T, U, fmInfo] = upLoads(car, LCs, opts)
%UPLOADS (SHADOW runs/_dev/steer, 21 Nov 2026) = runs/_dev/cadpack/tabs_r6p2/tabPickupLoads (same statics, same cases, unchanged loop)
% + the FRONT-LEFT UPRIGHT side loads per case for the upright topology study:
%   CP (tyre force at the contact patch, after the unsprung correction), UBJ, LBJ, TRO = force ON THE UPRIGHT from each joint, car axes (X rearward, Y left, Z up), N.
%   Taken as two-force-member statics from the chassis pickup vectors: UBJ = -(upperFront + upperRear); TRO = -tieRodInner;
%   LBJ = -(lowerFront + lowerRear + rockerPivot + damperChassis) (pushrod on the LOWER wishbone, F05C arm-mounted: lead decision 21 Nov keeps it there).
%   resid = sum(chassis pickups) - CP (should be ~0: no other path).  Also every 1x3 numeric field of cornerMemberForces' output is dumped (fmInfo) for cross-check.
if nargin < 3, opts = struct(); end
car = carDerive(car);
[hpF, hpR] = carHardpoints(car);
cor = struct('F', struct('hp', hpF, 'd', deriveCornerGeometry(hpF), 'sweep', car.derived.sweepFront, 'rate', car.derived.wheelRateFront_Npmm), ...
             'R', struct('hp', hpR, 'd', deriveCornerGeometry(hpR), 'sweep', car.derived.sweepRear, 'rate', car.derived.wheelRateRear_Npmm));
pivF = {'upperFront', 'FUFAI'; 'upperRear', 'FURAI'; 'lowerFront', 'FLFAI'; 'lowerRear', 'FLRAI'; 'tieRodInner', 'TRI'; 'rockerPivot', 'FBCP'; 'damperChassis', 'FDCP'};
pivR = {'upperFront', 'RUFAI'; 'upperRear', 'RURAI'; 'lowerFront', 'RLFAI'; 'lowerRear', 'RLRAI'; 'tieRodInner', 'RTLI'; 'rockerPivot', 'RBCP'; 'damperChassis', 'RDCP'};
rows = cell(0, 7); urows = cell(0, 7); fmInfo = {};
staticFz = LCs(1).staticFz;
useU = getfield_or(opts, 'unsprungInertia', true); mu = zeros(1, 4);
if useU
    try, Pm = massProperties(car); mu = Pm.unsprung_kg; mu(~isfinite(mu)) = 0; catch, mu = zeros(1, 4); end
end
LCs = mirrorCases(LCs);
for ic = 1:numel(LCs)
    c = LCs(ic);
    if strcmp(c.kind, 'design'), struck = {'FL', 'FR', 'RL', 'RR'}; else, struck = {''}; end
    for s = 1:numel(struck)
        nm = c.name;
        if ~isempty(struck{s}), nm = sprintf('%s - %s', c.name, struck{s}); end
        for w = {'FL', 'FR', 'RL', 'RR'}
            k = w{1}; ax = k(1); right = k(2) == 'R'; iw = find(strcmp({'FL', 'FR', 'RL', 'RR'}, k));
            if strcmp(c.kind, 'design')
                if strcmp(k, struck{s}), f = c.corners.([ax 'L']) .* [1, 1 - 2 * right, 1]; else, f = [0 0 staticFz(iw)]; end
            else
                f = c.corners.(k);
            end
            Fz0w = staticFz(iw);
            if useU, f = f - mu(iw) * [-c.ax, c.ay, 0] - [0 0 mu(iw) * 9.81]; Fz0w = Fz0w - mu(iw) * 9.81; end
            if right, f = f .* [1 -1 1]; end
            atWC = c.FxAtWheelCentre && ax == 'R';
            [P, Fm] = pickupForces(cor.(ax), f, Fz0w, atWC);
            if ax == 'F', piv = pivF; else, piv = pivR; end
            sideTag = '_L'; if right, sideTag = '_R'; end
            for q = 1:size(piv, 1)
                Fq = P.(piv{q, 1}); Fq = Fq(:)'; if right, Fq = Fq .* [1 -1 1]; end
                rows(end + 1, :) = {nm, c.kind, [piv{q, 2} sideTag], Fq(1), Fq(2), Fq(3), norm(Fq)}; %#ok<AGROW>
            end
            if strcmp(k, 'FL')
                g = @(n) reshape(P.(n), 1, 3);
                J = {'CP', f; 'UBJ', -(g('upperFront') + g('upperRear')); 'LBJ', -(g('lowerFront') + g('lowerRear') + g('rockerPivot') + g('damperChassis')); 'TRO', -g('tieRodInner'); ...
                     'resid', g('upperFront') + g('upperRear') + g('lowerFront') + g('lowerRear') + g('rockerPivot') + g('damperChassis') + g('tieRodInner') - f};
                for q = 1:size(J, 1), urows(end + 1, :) = {nm, c.kind, J{q, 1}, J{q, 2}(1), J{q, 2}(2), J{q, 2}(3), norm(J{q, 2})}; end %#ok<AGROW>
                if isempty(fmInfo), fmInfo = dumpVec(Fm, 'Fm'); end
            end
        end
    end
end
T = cell2table(rows, 'VariableNames', {'case', 'kind', 'pickup', 'Fx', 'Fy', 'Fz', 'F_N'});
U = cell2table(urows, 'VariableNames', {'case', 'kind', 'joint', 'Fx', 'Fy', 'Fz', 'F_N'});
end

function L = dumpVec(s, p)
L = {};
if isstruct(s) && isscalar(s)
    fn = fieldnames(s); for i = 1:numel(fn), L = [L, dumpVec(s.(fn{i}), [p '.' fn{i}])]; end %#ok<AGROW>
elseif isnumeric(s) && numel(s) == 3
    L = {sprintf('%s %s', p, mat2str(s(:)', 5))};
elseif isnumeric(s) && isscalar(s)
    L = {sprintf('%s %.4g', p, s)};
end
end

function [P, Fm] = pickupForces(C, f, Fz0, atWC)
ok = C.sweep.converged & isfinite(C.sweep.wheelTravel);
tr = min(max((f(3) - Fz0) / max(C.rate, 1e-6), min(C.sweep.wheelTravel(ok))), max(C.sweep.wheelTravel(ok)));
th = interp1(C.sweep.wheelTravel(ok), C.sweep.thetaL(ok), tr, 'linear', 'extrap');
[pose, fl] = solveCornerPose(C.hp, C.d, th, 0);
if ~fl.converged, pose = solveCornerPose(C.hp, C.d, 0, 0); end
Fm = cornerMemberForces(C.hp, C.d, pose, f, struct('FxAtWheelCentre', atWC));
P = Fm.pivots;
end

function LCs = mirrorCases(LCs)
out = LCs([]);
for i = 1:numel(LCs)
    c = LCs(i); out(end + 1) = c; %#ok<AGROW>
    if strcmp(c.kind, 'ggv') && abs(c.ay) > 0
        m = c; m.name = strrep(c.name, 'left turn', 'right turn'); if strcmp(m.name, c.name), m.name = [c.name ' (right turn)']; end
        m.ay = -c.ay; fl = [1 -1 1];
        m.corners = struct('FL', c.corners.FR .* fl, 'FR', c.corners.FL .* fl, 'RL', c.corners.RR .* fl, 'RR', c.corners.RL .* fl);
        out(end + 1) = m; %#ok<AGROW>
    end
end
LCs = out;
end
