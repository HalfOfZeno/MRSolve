% dev_mr005f_stage1 (4 Nov 2026, MR005-F, team: "from scratch, forego prior assumptions"): STATIONS AND WHEELBASE re-searched
% with the two inputs that biased MR005's wheelbase pick replaced by measured ones:
%  1. AERO: the FS-scored aero target (dev_mr005f_aero: ClA scan on mr005Score inside the FS T 8.2 box), not the 4.55 m^2
%     MR001 placeholder.
%  2. FRAME MASS AND STIFFNESS vs stations: optimizeFrameLayout scales a reference frame by the station-topology FE
%     (frameTorsionFE) mass and K ratios. The reference was MR002E's 2302 N m/deg hoop-node idealisation and an ASSUMED
%     6 kg/m; it is now CALIBRATED so the model returns, at design A's stations, the frame tonight's pipeline actually sized
%     there (frame_A_team: pickup-node mounts, aero pickups, FAT 71 / 550 km / 15 mm kerb, free-free K) plus the 1.0 kg gusset
%     allowance. Every other layout scales from that real frame.
% Mode env MR005F_S1 = 'surface' (GP surface, box K 900..5000 - the old box began at 1500, above every sized frame) |
% 'seed' (MR005F_L0 seed wheelbase) | 'pick' (direct ranking + pedal clearance + pedal tray -> reports/MR005F/MR005F_layout.mat).
% PICK RULE: best direct FS points; candidates within 2 sigma (3 pts) of the best tie, and the tie goes to the lightest frame
% (team: minimise tube lengths). Design A's stations are always a candidate (the reference).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); o4 = fullfile(root, 'reports', 'MR004');
o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F');
mode = getenv('MR005F_S1'); fprintf('MR005-F stage 1 (%s) start %s\n', mode, datestr(now));
AT = load(fullfile(out, 'aero_target.mat'));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; arbFix = L.arbFix; aF = L.aF; aR = L.aR;
J = load(fullfile(o3, 'stage1j.mat'), 'pick', 'Tmin'); Tmin = J.Tmin;
base = mr005Base(); base.aero.CL = AT.target / base.aero.A; base.aero.CD = (AT.CdAb + AT.target / AT.LD) / base.aero.A;
switch mode
    case 'surface'
        lo = [0.36 0.285 295 1.525 900 1.10 1.10]; hi = [0.50 0.335 345 1.700 5000 1.40 1.40];   % tracks 1.10..1.40 m: any pair keeps FS T 2.9.2 (>= 75 %)
        names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg', 'trackFront_m', 'trackRear_m'};
        try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 4); end, catch ME, fprintf('no pool: %s\n', ME.message); end
        t0 = tic;
        RS = responseSurface(@(x) mr003SurrogateEvalTimes(x, base, ctx, aF, aR, Vc, arbFix), lo, hi, struct('N', 130, 'nHold', 26, 'names', {names}, 'parallel', true));
        G = gpSurface(RS); fprintf('surface %.0f s, failed %d; GP R2 hold-out %s\n', toc(t0), RS.nFailed, mat2str(G.R2hold, 4));
        save(fullfile(out, 'stage1_surface.mat'), 'RS', 'G', 'lo', 'hi', 'names');
    case 'seed'
        L0 = str2double(getenv('MR005F_L0')); tag = sprintf('L%d', round(L0));
        Ls = load(fullfile(out, 'stage1_surface.mat')); RS = Ls.RS; G = Ls.G;
        [base, mRef] = calibrateFrame(base, out, o5);
        B = mr005FrameBase(); B.frame.mass = mRef;
        sur = struct('lo', RS.lo, 'hi', RS.hi, 'names', {RS.names}, 'predict', @(x) fsScore2027(sel4(G.predict(x)), Tmin));
        x0 = J.pick; x0.L = L0;
        t1 = tic;
        [cB, RB] = optimizeFrameLayout(base, sur, struct('base', B, 'configs', {{'full'}}, 'fixedVars', struct('lean', 8), 'x0', x0, 'nStarts', 1, ...
            'maxEvals', 3000, 'rules', struct('fast', true)));
        fprintf('\n== %s (%.0f s) ==\n', tag, toc(t1)); fprintf('  %s\n', RB.lines{:});
        cB.geometry.trackFront_m = RB.setupX(1); cB.geometry.trackRear_m = RB.setupX(2); if isfield(cB, 'derived'), cB = rmfield(cB, 'derived'); end
        fprintf('tracks %.0f / %.0f mm\n', 1000 * RB.setupX);
        [P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin);
        fm = cB.mass.components(find(contains({cB.mass.components.name}, 'Chassis frame'), 1)).mass_kg;
        fprintf('DIRECT %s: L %.1f, %.2f FS pts %s, frame %.2f kg, K %.0f, car %.1f kg\n', tag, RB.S.L, P3, mat2str(per3, 4), fm, cB.chassis.torsionalStiffness_NmPerDeg, cB.mass.total_kg);
        save(fullfile(out, sprintf('stage1_%s.mat', tag)), 'cB', 'RB', 'B', 'P3', 'T3', 'A3', 'per3', 'L0', 'fm');
    case 'ref'
        % design A's stations under the same calibrated model: the reference every proposal must be compared with
        [base, mRef] = calibrateFrame(base, out, o5); Ly = load(fullfile(o5, 'MR005_layout.mat')); Ly.B.frame.mass = mRef;
        cB = calibratedFE(base, Ly.B, Ly.S, mRef);
        [P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin);
        fm = cB.mass.components(find(contains({cB.mass.components.name}, 'Chassis frame'), 1)).mass_kg;
        RB = struct('S', Ly.S, 'feasible', true, 'v', Ly.R.v); B = Ly.B; L0 = 1000 * Ly.S.L / 1000;
        fprintf('DIRECT ref (design A stations): L %.1f, %.2f FS pts %s, frame %.2f kg, K %.0f\n', Ly.S.L, P3, mat2str(per3, 4), fm, cB.chassis.torsionalStiffness_NmPerDeg);
        save(fullfile(out, 'stage1_ref.mat'), 'cB', 'RB', 'B', 'P3', 'T3', 'A3', 'per3', 'L0', 'fm');
    case 'pick'
        F = dir(fullfile(out, 'stage1_L*.mat')); F = [F; dir(fullfile(out, 'stage1_ref.mat'))]; rows = cell(0, 7); Ds = {};
        for k = 1:numel(F)
            D = load(fullfile(out, F(k).name)); Ds{end + 1} = D; %#ok<SAGROW>
            rows(end + 1, :) = {F(k).name, D.RB.S.L, logical(D.RB.feasible), D.P3, D.fm, D.cB.chassis.torsionalStiffness_NmPerDeg, mat2str(D.T3, 5)}; %#ok<SAGROW>
        end
        T = cell2table(rows, 'VariableNames', {'file', 'L', 'feasible', 'direct', 'frame_kg', 'K', 'times'}); disp(T);
        ok = find(T.feasible); [Pb, jb] = max(T.direct(ok)); tie = ok(T.direct(ok) >= Pb - 3);
        [~, jl] = min(T.frame_kg(tie)); j = tie(jl);
        fprintf('PICK %s: L %.1f, direct %.2f (best %.2f), frame %.2f kg - %d candidates inside 2 sigma, lightest frame taken\n', ...
            T.file{j}, T.L(j), T.direct(j), Pb, T.frame_kg(j), numel(tie));
        writetable(T, fullfile(out, 'MR005F_stage1_pick.csv')); pickedFile = T.file{j}; save(fullfile(out, 'stage1_pick.mat'), 'pickedFile');
        D = Ds{j}; car = D.cB; S = D.RB.S; B = D.B; R = D.RB; p = D.P3;
        if ~strcmp(T.file{j}, 'stage1_ref.mat')
            % FS T 3.20.1 pedal clearance and the pedal tray, as dev_mr005_stage1pick (unchanged method)
            x0b = S.bh.x; B.pedalBox.clearance = 3; S2 = frameStations(B, R.v);
            fn2 = setdiff(fieldnames(S), fieldnames(S2)); for k2 = 1:numel(fn2), S2.(fn2{k2}) = S.(fn2{k2}); end
            R2 = checkFrameRules(S2);
            if R2.nFailed == 0, S = S2; fprintf('pedal clearance: bulkhead X %.1f -> %.1f\n', x0b, S.bh.x); else, B.pedalBox.clearance = 28; end
            F4 = load(fullfile(o4, 'solve_front_car_trayC.mat')); xPosts = [F4.hp.lower.legPoints(1, 1), F4.hp.upper.legPoints(1, 1)];
            zRail = @(x) S.bh.z0 + (S.fh.baseZ - S.bh.z0) * (x - S.bh.x) / (S.fh.x - S.bh.x);
            zTray = max(zRail(xPosts)) + S.tubeR + 3; dz = max(zTray - S.pedalEnv(3, 1), 0);
            xCrit = S.bh.x + (zTray - S.tubeR - 3 - S.bh.z0) * (S.fh.x - S.bh.x) / (S.fh.baseZ - S.bh.z0);
            S.pedalEnv(3, :) = [zTray, zTray + 230 + 5];
            if isfield(S, 'pedalEnvPedal'), S.pedalEnvPedal(3, :) = [zTray, zTray + 230 + 5]; end
            if isfield(S, 'pedalEnvMC'), S.pedalEnvMC(3, :) = [zTray, zTray + 112 + 5]; end
            S.pedalTray = struct('dz', dz, 'zTray', zTray, 'xMin', xCrit, 'note', 'pedal box on floor laterals at the FLFAI / FUFAI post feet');
            Rr = checkFrameRules(S); fprintf('rules on the picked layout: %d rows fail\n', Rr.nFailed);
            save(fullfile(out, 'MR005F_layout.mat'), 'car', 'S', 'B', 'R', 'p');
        else
            copyfile(fullfile(o5, 'MR005_layout.mat'), fullfile(out, 'MR005F_layout.mat'));
            fprintf('design A stations kept (inside 2 sigma and lightest) - the running front solves stay valid\n');
        end
        fprintf('LAYOUT %s\n', T.file{j});
end
fprintf('STAGE1 %s DONE %s\n', mode, datestr(now));

function Y = sel4(Y), Y = Y(:, 1:4); end


function [base, mRef] = calibrateFrame(base, out, o5)
% the frame model's references set so that design A's stations return tonight's sized frame: optimizeFrameLayout scales
% K = K0 (carRef) x FE K ratio and frame mass = B.frame.mass x FE tube-mass ratio, both against the base stations T0
FA = load(fullfile(out, 'frame_A_team.mat')); Ly = load(fullfile(o5, 'MR005_layout.mat')); B = mr005FrameBase();
TA = frameTorsionFE(Ly.S); T0 = frameTorsionFE(frameStations(B, struct('dd', B.diff.x - B.L0))); rM = TA.mass_kg / T0.mass_kg; rK = TA.K_NmPerDeg / T0.K_NmPerDeg;
mA = B.frame.mass * rM + FA.R.mass_kg - FA.R.baseline.mass_kg + 1.0;   % the MR005 stage-1 frame at S_A + carMR005's sized-frame change + gussets
kA = FA.R.Kcar_NmPerDeg; mRef = mA / rM;
base.chassis.torsionalStiffness_NmPerDeg = kA / rK;
fprintf('frame model calibrated to frame_A_team: design A stations -> %.2f kg frame, K %.0f N m/deg (ref %.2f kg, K0 %.0f; FE ratios %.3f / %.3f)\n', mA, kA, mRef, kA / rK, rM, rK);
end

function c = calibratedFE(base, B, S, mRef)
% = optimizeFrameLayout's own final step on the calibrated references
T0 = frameTorsionFE(frameStations(mr005FrameBase(), struct('dd', B.diff.x - B.L0))); TS = frameTorsionFE(S);
c = frameLayoutApply(base, B, S, struct('frameMass_kg', mRef * TS.mass_kg / T0.mass_kg));
c.chassis.torsionalStiffness_NmPerDeg = base.chassis.torsionalStiffness_NmPerDeg * TS.K_NmPerDeg / T0.K_NmPerDeg;
end
