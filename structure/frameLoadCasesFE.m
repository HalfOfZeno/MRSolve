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
LCs = getfield_or(opts, 'cases', []); if isempty(LCs), LCs = loadCases(car); end
[hpF, hpR] = carHardpoints(car);
cor = struct('F', struct('hp', hpF, 'd', deriveCornerGeometry(hpF), 'sweep', car.derived.sweepFront, 'rate', car.derived.wheelRateFront_Npmm), ...
             'R', struct('hp', hpR, 'd', deriveCornerGeometry(hpR), 'sweep', car.derived.sweepRear, 'rate', car.derived.wheelRateRear_Npmm));
pivF = {'upperFront', 'FUFAI'; 'upperRear', 'FURAI'; 'lowerFront', 'FLFAI'; 'lowerRear', 'FLRAI'; 'tieRodInner', 'TRI'; 'rockerPivot', 'FBCP'; 'damperChassis', 'FDCP'};
pivR = {'upperFront', 'RUFAI'; 'upperRear', 'RURAI'; 'lowerFront', 'RLFAI'; 'lowerRear', 'RLRAI'; 'tieRodInner', 'RTLI'; 'rockerPivot', 'RBCP'; 'damperChassis', 'RDCP'};
nN = size(FM.X, 1);
LC = struct('name', {}, 'F', {}, 'kind', {}); rows = cell(0, 3); chainN = 0;
staticFz = LCs(1).staticFz;
for ic = 1:numel(LCs)
    c = LCs(ic);
    if strcmp(c.kind, 'design')
        struck = {'FL', 'RL'};
    else
        struck = {''};
    end
    for s = 1:numel(struck)
        F = zeros(nN, 6); nm = c.name;
        if ~isempty(struck{s}), nm = sprintf('%s - %s', c.name, struck{s}); end
        for w = {'FL', 'FR', 'RL', 'RR'}
            k = w{1}; ax = k(1); right = k(2) == 'R'; iw = find(strcmp({'FL', 'FR', 'RL', 'RR'}, k));
            if strcmp(c.kind, 'design')
                if strcmp(k, struck{s}), f = c.corners.(k); else, f = [0 0 staticFz(iw)]; end
            else
                f = c.corners.(k);
            end
            if right, f = f .* [1 -1 1]; end                                   % onto the left-corner model
            atWC = c.FxAtWheelCentre && ax == 'R';
            P = pickupForces(cor.(ax), f, staticFz(iw), atWC);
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
            spr = [FM.V.SPR_X FM.V.SPR_Y FM.V.SPR_Z]; dif = FM.loadPoint.DIFF_L;
            u = (spr - dif) .* [1 0 1]; u = u / norm(u);
            wR = (FM.V.POST_Y - spr(2)) / (2 * FM.V.POST_Y); wL = 1 - wR;   % the chain plane is nearer the right post
            if isfield(FM.loadNode, 'DIFFU_L')
                % carrier structure to the post nodes (MR004 OPT_DIFF_NODES): lever split by height between the base
                % node and the rear-engine-lateral node
                zl = FM.loadFoot.DIFF_L(3); zu = FM.loadFoot.DIFFU_L(3); zd = FM.loadPoint.DIFF_L(3);
                wU = min(max((zd - zl) / (zu - zl), 0), 1); wLo = 1 - wU;
                for sd = {'L', 'R'}
                    w = wL; if strcmp(sd{1}, 'R'), w = wR; end
                    n1 = FM.loadNode.(['DIFF_' sd{1}]); n2 = FM.loadNode.(['DIFFU_' sd{1}]);
                    F(n1, 1:3) = F(n1, 1:3) + wLo * w * Tc * u; F(n2, 1:3) = F(n2, 1:3) + wU * w * Tc * u;
                end
            else
                nL = FM.loadNode.DIFF_L; nR = FM.loadNode.DIFF_R;
                F(nL, 1:3) = F(nL, 1:3) + wL * Tc * u; F(nR, 1:3) = F(nR, 1:3) + wR * Tc * u;
            end
            for L = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, ne = FM.loadNode.(L{1}); F(ne, 1:3) = F(ne, 1:3) - Tc * u / 4; end
        end
        LC(end + 1) = struct('name', nm, 'F', F, 'kind', c.kind); %#ok<AGROW>   % kind: 'ggv' (recurring) | 'design' (rare)
    end
end
% ---- lumped sprung masses (the frame tubes are added by frameFE) ----
mN = zeros(nN, 1);
Cm = car.mass.components;
for k = 1:numel(Cm)
    if ~Cm(k).sprung || contains(Cm(k).name, 'Chassis frame'), continue, end
    p = [Cm(k).x_mm, Cm(k).y_mm, Cm(k).z_mm];
    if contains(Cm(k).name, 'Engine')
        for L = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, ne = FM.loadNode.(L{1}); mN(ne) = mN(ne) + Cm(k).mass_kg / 4; end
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
