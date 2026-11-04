function [LC, mN, info] = frameLoadCasesFE(car, FM, opts)
%FRAMELOADCASESFE The frame's design load cases on the beam model of structure/frameMacroModel.m (4 Nov 2026, MR004):
% the suspension's own load cases (structure/loadCases.m - lap-sim peak lateral, braking, traction, combined, and the
% 3 g bump / 3 g + 2 g curb design cases on one wheel) turned into chassis pickup forces at all four corners
% (structure/cornerMemberForces.m), applied at the tab feet with the tab-offset moment, plus the chain pull between the
% diff carriers and the engine lugs under traction. The car's own masses go to the nodes for inertia relief.
%
%   [LC, mN, info] = frameLoadCasesFE(car, FM)
%   [LC, mN, info] = frameLoadCasesFE(car, FM, opts)   opts.cases (a loadCases output to reuse)
%   LC   struct array: .name, .F (nodes x 6: N, N mm), .kind ('ggv' = recurring lap-sim peak, 'design' = rare bump / curb)
%   mN   nodes x 1 lumped mass (kg) of the sprung car minus the frame tubes (the FE adds those)
%   info .pickups table (case, pickup, |F|), .chain_N
% Corners: the ggv cases are LEFT turns / straight line (the right corner is the outer / mirrored wheel); the design
% cases load ONE wheel (FL, then RL) with the other three at their static load. Right turns are the mirror image -
% optimizeFrameMembers sizes left / right pairs together, so the mirror cases are covered.
if nargin < 3 || isempty(opts), opts = struct(); end
car = carDerive(car);
unitMode = getfield_or(opts, 'unit', false);
LCs = getfield_or(opts, 'cases', []); if isempty(LCs) && ~unitMode, LCs = loadCases(car); end
[hpF, hpR] = carHardpoints(car);
cor = struct('F', struct('hp', hpF, 'd', deriveCornerGeometry(hpF), 'sweep', car.derived.sweepFront, 'rate', car.derived.wheelRateFront_Npmm), ...
             'R', struct('hp', hpR, 'd', deriveCornerGeometry(hpR), 'sweep', car.derived.sweepRear, 'rate', car.derived.wheelRateRear_Npmm));
pivF = {'upperFront', 'FUFAI'; 'upperRear', 'FURAI'; 'lowerFront', 'FLFAI'; 'lowerRear', 'FLRAI'; 'tieRodInner', 'TRI'; 'rockerPivot', 'FBCP'; 'damperChassis', 'FDCP'};
pivR = {'upperFront', 'RUFAI'; 'upperRear', 'RURAI'; 'lowerFront', 'RLFAI'; 'lowerRear', 'RLRAI'; 'tieRodInner', 'RTLI'; 'rockerPivot', 'RBCP'; 'damperChassis', 'RDCP'};
nN = size(FM.X, 1);
LC = struct('name', {}, 'F', {}, 'kind', {}); rows = cell(0, 3); chainN = 0;
if unitMode
    % opts.unit (4 Nov 2026, fatigue spectrum): the linear basis instead of the design cases - a 1 N tyre force per corner
    % and car axis at the ride pose (rear Fx twice: at the contact patch = braking, at the wheel centre = inboard drive)
    % plus a 1 N chain tension. structure/frameFatigueSpectrum.m combines them sample by sample along the lap.
    [LC, info] = unitCases(car, FM, cor, pivF, pivR, nN); mN = lumpedMasses(car, FM); return
end
staticFz = LCs(1).staticFz;
% unsprung corners (4 Nov 2026 review): each wheel + upright + brake + half the links reacts its own weight and inertia
% at the tyre, so the chassis pickups see the tyre force minus m_u (a - g). Sending the full tyre force to the pickups
% overstated every recurring pickup load by the unsprung fraction (~17 % on MR004). opts.unsprungInertia = false restores
% the old (conservative) behaviour.
useU = getfield_or(opts, 'unsprungInertia', true); mu = zeros(1, 4);
if useU
    try, Pm = massProperties(car); mu = Pm.unsprung_kg; mu(~isfinite(mu)) = 0; catch, mu = zeros(1, 4); end
end
% mirror cases (4 Nov 2026 review): right turns too, and all four wheels struck - left / right pairs share a size, but the
% single asymmetric members (engine mounts A-D, the rear damper bridge, the chain side) and the asymmetric masses do not
% see a mirror otherwise
LCs = mirrorCases(LCs);
for ic = 1:numel(LCs)
    c = LCs(ic);
    if strcmp(c.kind, 'design')
        struck = {'FL', 'FR', 'RL', 'RR'};
    else
        struck = {''};
    end
    for s = 1:numel(struck)
        F = zeros(nN, 6); nm = c.name;
        if ~isempty(struck{s}), nm = sprintf('%s - %s', c.name, struck{s}); end
        for w = {'FL', 'FR', 'RL', 'RR'}
            k = w{1}; ax = k(1); right = k(2) == 'R'; iw = find(strcmp({'FL', 'FR', 'RL', 'RR'}, k));
            if strcmp(c.kind, 'design')
                if strcmp(k, struck{s}), f = c.corners.([ax 'L']) .* [1, 1 - 2 * right, 1]; else, f = [0 0 staticFz(iw)]; end   % the right wheel: mirror of the left
            else
                f = c.corners.(k);
            end
            % car frame: a = [-ax, ay, 0] (forward = -X, left = +Y; loadCases' tyre forces follow the same convention); the
            % inertia acts at the wheel centre, applied here at the contact patch (a ~m_u a R moment error, small)
            Fz0w = staticFz(iw);
            if useU, f = f - mu(iw) * [-c.ax, c.ay, 0] - [0 0 mu(iw) * 9.81]; Fz0w = Fz0w - mu(iw) * 9.81; end
            if right, f = f .* [1 -1 1]; end                                   % onto the left-corner model
            atWC = c.FxAtWheelCentre && ax == 'R';
            P = pickupForces(cor.(ax), f, Fz0w, atWC);
            if ax == 'F', piv = pivF; else, piv = pivR; end
            sideTag = '_L'; if right, sideTag = '_R'; end
            for q = 1:size(piv, 1)
                ln = [piv{q, 2} sideTag];
                if ~isfield(FM.loadNode, ln), continue, end
                Fq = P.(piv{q, 1}); if right, Fq = Fq .* [1 -1 1]; end
                n = FM.loadNode.(ln); arm = FM.loadPoint.(ln) - FM.X(n, :);
                F(n, 1:3) = F(n, 1:3) + Fq; F(n, 4:6) = F(n, 4:6) + cross(arm, Fq);
                rows(end + 1, :) = {nm, ln, norm(Fq)}; %#ok<AGROW>
            end
        end
        % chain pull under traction: diff carriers pulled toward the engine sprocket, the engine pulled back
        if strcmp(c.kind, 'ggv') && c.ax > 0 && isfield(FM.loadNode, 'DIFF_L')
            dl = car.powertrain.driveline; z = dl.rearSprocketTeeth; pch = dl.chainPitch_mm;
            pdR = pch / sind(180 / z);
            FxR = abs(c.corners.RL(1) + c.corners.RR(1)); Tw = FxR * FM.V.RWC_Z / 1000;   % N m at the axle
            Tc = Tw / (pdR / 2 / 1000); chainN = max(chainN, Tc);
            F = addChain(FM, F, Tc, car);
        end
        % wing downforce + drag at the aero pickups at this case's speed (MR005-F): the tyre loads already carry the
        % downforce, so the frame now sees where it enters as well as where it leaves
        if isfield(c, 'V_mps') && c.V_mps > 0, F = aeroMountLoads(car, FM, c.V_mps, F); end
        LC(end + 1) = struct('name', nm, 'F', F, 'kind', c.kind); %#ok<AGROW>   % kind: 'ggv' (recurring) | 'design' (rare)
    end
end
mN = lumpedMasses(car, FM);
info.pickups = cell2table(rows, 'VariableNames', {'case', 'pickup', 'F_N'});
info.chain_N = chainN; info.cases = LCs;
end

function P = pickupForces(C, f, Fz0, atWC)
% chassis pickup forces of one (left) corner under tyre force f, at the travel the load change gives
ok = C.sweep.converged & isfinite(C.sweep.wheelTravel);
tr = min(max((f(3) - Fz0) / max(C.rate, 1e-6), min(C.sweep.wheelTravel(ok))), max(C.sweep.wheelTravel(ok)));
th = interp1(C.sweep.wheelTravel(ok), C.sweep.thetaL(ok), tr, 'linear', 'extrap');
[pose, fl] = solveCornerPose(C.hp, C.d, th, 0);
if ~fl.converged, pose = solveCornerPose(C.hp, C.d, 0, 0); end
Fm = cornerMemberForces(C.hp, C.d, pose, f, struct('FxAtWheelCentre', atWC));
P = Fm.pivots;
end

function F = addChain(FM, F, Tc, car)
% chain tension Tc (N) on the TIGHT (top) strand under drive (4 Nov 2026 review: the old version pulled along the
% centre-to-centre line, 18-25 deg off the strand, and gave each engine lug Tc/4 with no moment - ~1.3 kN m of
% fictitious roll / yaw). Statics: the strand pulls the engine sprocket rearward along the strand at its tangent point,
% and the engine reacts that force AND its moment through the four lugs (rigid crankcase: least-norm rigid distribution);
% it pulls the rear sprocket forward at its tangent point - the force goes through the diff bearings into the carrier
% nodes, the torque Tc rR into the axle and the wheels (the tyre Fx is applied at the wheel centre for an inboard drive).
% The frame's net load is then (0, Tc rR, 0): the axle-torque reaction, as it must be.
dl = car.powertrain.driveline; pch = dl.chainPitch_mm;
rF = pch / (2 * sind(180 / getfield_or(dl, 'frontSprocketTeeth', 13))); rR = pch / (2 * sind(180 / dl.rearSprocketTeeth));
CF = [FM.V.SPR_X FM.V.SPR_Y FM.V.SPR_Z]; CR = [FM.V.DIFF_X FM.V.SPR_Y FM.V.DIFF_Z];   % rear sprocket on the diff axis, in the chain plane
d = CR([1 3]) - CF([1 3]); Lc = norm(d); e = d / Lc; n = [-e(2), e(1)];                 % side view (x, z); n points up
sb = (rR - rF) / Lc; cb = sqrt(max(1 - sb^2, 0)); np = n * cb - e * sb;                % normal of the upper tangent
PF = CF; PF([1 3]) = CF([1 3]) + rF * np; PR = CR; PR([1 3]) = CR([1 3]) + rR * np;
t = (PR - PF) / norm(PR - PF);                                                          % strand direction, front -> rear
% engine side: Tc t at PF, through the lugs
L = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}; nl = cellfun(@(q) FM.loadNode.(q), L);
F(nl, 1:3) = F(nl, 1:3) + rigidSplit(FM.X(nl, :), PF, Tc * t);
% rear side: -Tc t at the sprocket centre (its torque goes into the axle), through the carrier nodes
if isfield(FM.loadNode, 'DIFFU_L'), cn = {'DIFF_L', 'DIFF_R', 'DIFFU_L', 'DIFFU_R'}; else, cn = {'DIFF_L', 'DIFF_R'}; end
nc = cellfun(@(q) FM.loadNode.(q), cn);
F(nc, 1:3) = F(nc, 1:3) + rigidSplit(FM.X(nc, :), CR, -Tc * t);
end

function f = rigidSplit(P, P0, F0)
% least-norm nodal forces (k x 3) on the nodes P that are statically equivalent to force F0 at P0 (force and moment)
k = size(P, 1); A = zeros(6, 3 * k); S = @(v) [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
for i = 1:k, A(1:3, 3 * i - 2:3 * i) = eye(3); A(4:6, 3 * i - 2:3 * i) = S(P(i, :) - P0); end
x = pinv(A) * [F0(:); 0; 0; 0]; f = reshape(x, 3, k).';
end

function [LC, info] = unitCases(car, FM, cor, pivF, pivR, nN)
% 1 N per corner and axis at the ride pose, on the chassis pickups (with the tab moments), + a 1 N chain tension
LC = struct('name', {}, 'F', {}, 'kind', {}); names = {};
whe = {'FL', 'FR', 'RL', 'RR'};
for iw = 1:4
    k = whe{iw}; ax = k(1); right = k(2) == 'R';
    if ax == 'F', comps = {'Fx', [1 0 0], false; 'Fy', [0 1 0], false; 'Fz', [0 0 1], false}; piv = pivF;
    else, comps = {'FxCP', [1 0 0], false; 'FxWC', [1 0 0], true; 'Fy', [0 1 0], false; 'Fz', [0 0 1], false}; piv = pivR; end
    sideTag = '_L'; if right, sideTag = '_R'; end
    for q = 1:size(comps, 1)
        f = comps{q, 2}; if right, f = f .* [1 -1 1]; end                 % onto the left-corner model
        P = pickupForcesAt(cor.(ax), f, comps{q, 3});
        F = zeros(nN, 6);
        for j = 1:size(piv, 1)
            ln = [piv{j, 2} sideTag];
            if ~isfield(FM.loadNode, ln), continue, end
            Fq = P.(piv{j, 1}); if right, Fq = Fq .* [1 -1 1]; end
            n = FM.loadNode.(ln); arm = FM.loadPoint.(ln) - FM.X(n, :);
            F(n, 1:3) = F(n, 1:3) + Fq; F(n, 4:6) = F(n, 4:6) + cross(arm, Fq);
        end
        nm = sprintf('unit %s %s', k, comps{q, 1}); names{end + 1} = nm; %#ok<AGROW>
        LC(end + 1) = struct('name', nm, 'F', F, 'kind', 'unit'); %#ok<AGROW>
    end
end
F = zeros(nN, 6); if isfield(FM.loadNode, 'DIFF_L'), F = addChain(FM, F, 1, car); end
LC(end + 1) = struct('name', 'unit chain tension', 'F', F, 'kind', 'unit'); names{end + 1} = 'unit chain tension';
info = struct('unitNames', {names});
end

function P = pickupForcesAt(C, f, atWC)
% chassis pickup forces of one (left) corner under tyre force f at the RIDE pose (the linear basis: statics are linear in f)
ok = C.sweep.converged & isfinite(C.sweep.wheelTravel);
th = interp1(C.sweep.wheelTravel(ok), C.sweep.thetaL(ok), 0, 'linear', 'extrap');
[pose, fl] = solveCornerPose(C.hp, C.d, th, 0);
if ~fl.converged, pose = solveCornerPose(C.hp, C.d, 0, 0); end
Fm = cornerMemberForces(C.hp, C.d, pose, f, struct('FxAtWheelCentre', atWC));
P = Fm.pivots;
end

function mN = lumpedMasses(car, FM)
% lumped sprung masses (the frame tubes are added by frameFE)
nN = size(FM.X, 1);
mN = zeros(nN, 1);
Cm = car.mass.components;
for k = 1:numel(Cm)
    if ~Cm(k).sprung || contains(Cm(k).name, 'Chassis frame'), continue, end
    p = [Cm(k).x_mm, Cm(k).y_mm, Cm(k).z_mm];
    if contains(Cm(k).name, 'Engine')
        % at its own CG node (frameMacroModel ENG_CG, tied rigidly to the lugs) when the model has one, else 1/4 per lug
        if isfield(FM.loadNode, 'ENG_CG'), mN(FM.loadNode.ENG_CG) = mN(FM.loadNode.ENG_CG) + Cm(k).mass_kg;
        else, for L = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, ne = FM.loadNode.(L{1}); mN(ne) = mN(ne) + Cm(k).mass_kg / 4; end, end
        continue
    end
    if strcmp(Cm(k).name, 'Driver')
        % the driver reaches the frame through the harness and the seat: shoulder belts -> harness-bar ends (35 %),
        % lap / anti-sub belts -> MH base (35 %), seat -> the floor laterals (30 %)
        V = FM.V; mzt = V.MH_ZTAPER; mx = @(z) V.MH_X + (z - V.MH_BASE_Z) * tand(getfield_or(V, 'MH_LEAN', 0));
        pts = {[mx(mzt) V.MH_Y mzt], [mx(mzt) -V.MH_Y mzt], [mx(V.SIS_LO_Z) V.MH_Y V.SIS_LO_Z], [mx(V.SIS_LO_Z) -V.MH_Y V.SIS_LO_Z], ...
               [V.FLOOR_X1 150 V.SIS_LO_Z], [V.FLOOR_X1 -150 V.SIS_LO_Z], [V.FLOOR_X2 150 V.SIS_LO_Z], [V.FLOOR_X2 -150 V.SIS_LO_Z]};
        sh = [0.175 0.175 0.175 0.175 0.075 0.075 0.075 0.075];
        for q = 1:numel(pts), [~, nq] = min(vecnorm(FM.X - pts{q}, 2, 2)); mN(nq) = mN(nq) + Cm(k).mass_kg * sh(q); end
        continue
    end
    nn = 6;   % components bolt on through brackets / panels: spread over the 6 nearest nodes
    dd = vecnorm(FM.X - p, 2, 2); [ds, o] = sort(dd); o = o(1:nn); w = 1 ./ max(ds(1:nn), 1); w = w / sum(w);
    mN(o) = mN(o) + Cm(k).mass_kg * w;
end
end

function LCs = mirrorCases(LCs)
% the right-turn mirror of every recurring case with a lateral acceleration (corners swapped L <-> R, Fy reversed)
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
