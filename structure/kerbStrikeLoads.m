function K = kerbStrikeLoads(car, opts)
%KERBSTRIKELOADS The frame's rare vertical design case from the SimSuite's own 36-state transient (4 Nov 2026, MR004
% review), replacing the 3 g bump / 3 g + 2 g curb PLACEHOLDERS of structure/structureDefaults.m.
%
% VERTICAL. The car runs straight at speed V over a cosine kerb under its left wheels (front-left, then rear-left) on the
% 7-DOF model with the unsprung heave DOFs (tyre spring + damper under each wheel). The design load is the peak force the
% suspension puts on the chassis at the struck corner - FzLink: springs, dampers, bars and the links' jacking - which is
% the tyre load MINUS what the unsprung mass's own inertia takes (a 3 g "tyre load" sent straight into the pickups
% overstates the chassis load by that inertia). Factor = (FzLink peak + m_u g) / static tyre load, i.e. the tyre-equivalent
% load factor frameLoadCasesFE expects (it subtracts the unsprung weight again).
% LATERAL (curb strike). The frame need not be stronger than the suspension that feeds it: the lateral tyre force is capped
% at what the corner's weakest link carries (axial: A Sy in tension, Johnson / Euler in compression, K = 1) - the links
% are the fuse. The curb case keeps the placeholder 2 g only where the links could transmit more.
%
%   K = kerbStrikeLoads(car)        K = kerbStrikeLoads(car, opts)
%   opts.V_mps     strike speed (default: the 95th-percentile speed WHILE CORNERING - |ay| >= 70 % of the lap's peak - on
%                  the endurance-ensemble laps: kerbs sit at corners)
%   opts.height_m  kerb height (default 0.025), opts.length_m (default 1.0, the cosine's base length). Basis (4 Nov 2026,
%                  tests/dev/dev_mr004_kerb_grid.m): 25 mm at the cornering V95 (67 km/h) gives 3.3 g front / 2.9 g rear -
%                  the 3 g heritage factor is that event; 50 mm gives 4.5-5.7 g and 75 mm 7-16 g (beyond the suspension's
%                  travel - the model has no bump stop), abuse cases where the links are the fuse. The struck wheel leaves
%                  the ground even at 25 mm: the tyre's vertical damping is still a PLACEHOLDER (300 N s/m) - calibrate it.
%   K.factor (1 x 2, front / rear tyre-equivalent vertical factor), K.factorMax, K.peakFzLink_N, K.staticFz_N, K.V_mps,
%   K.curbLateralCap_g (1 x 2), K.res (the two transient runs' logs)
if nargin < 2 || isempty(opts), opts = struct(); end
h = getfield_or(opts, 'height_m', 0.025); Lk = getfield_or(opts, 'length_m', 1.0);
car = carDerive(car); veh = build_vehicle(car);
V = getfield_or(opts, 'V_mps', []);
st = getfield_or(car, 'structure', structureDefaults()); ggv = build_ggv(veh, st.speeds_mps);
if isempty(V)
    root = fileparts(fileparts(mfilename('fullpath')));
    L = load(fullfile(root, 'reports', 'MR003', 'stage1i_surface.mat'), 'ctx'); vv = []; aa = [];
    for k = 1:numel(L.ctx.tracks.endurance), r = lap_sim(L.ctx.tracks.endurance{k}, veh, ggv, 2); vv = [vv; r.V(:)]; aa = [aa; abs(r.lat_g(:))]; end %#ok<AGROW>
    vv = sort(vv(aa >= 0.7 * max(aa))); V = vv(ceil(0.95 * numel(vv)));
end
c2 = car; c2.transient = getfield_or(car, 'transient', struct()); c2.transient.unsprungDof = true;
M0 = transientBuildModel(c2, veh);
t1 = 0.3; X1 = M0.a + V * t1;                                         % the front-left wheel reaches the kerb at ~0.3 s
c2.transient.road = struct('n', 1, 'X', X1, 'Y', M0.tF / 2, 'R', Lk / 2, 'H', h);
man = struct('name', 'kerb strike (left wheels)', 'V0', V, 'tEnd', t1 + M0.L / V + 0.6, 'steerFcn', @(t) 0);
res = maneuverSim(c2, man, struct('useMex', false, 'log_dt', 0.001));
if ~isfield(res, 'FzLink') || all(isnan(res.FzLink(:))), error('kerbStrikeLoads: maneuverSim does not log FzLink'); end
i0 = max(1, find(res.t >= 0.1, 1));                                   % trimmed straight running before the kerb
Fs = res.FzLink(:, i0); Pm = massProperties(car); mu = Pm.unsprung_kg; mu(~isfinite(mu)) = 0;
Fz0 = [veh.Fz_front_static / 2, veh.Fz_front_static / 2, veh.Fz_rear_static / 2, veh.Fz_rear_static / 2];
pk = max(res.FzLink, [], 2).';
K.peakFzLink_N = pk; K.staticFzLink_N = Fs.'; K.staticFz_N = Fz0;
K.factor = [(pk(1) + mu(1) * 9.81) / Fz0(1), (pk(3) + mu(3) * 9.81) / Fz0(3)];
K.factorMax = max(K.factor); K.V_mps = V; K.ayMax_g = max(ggv.ay_max) / 9.81; K.height_m = h; K.length_m = Lk; K.res = res;
K.minTyreFz_N = min(res.Fz, [], 2).';                                 % < 0 would be a wheel off the ground
% ---- lateral cap: the corner's weakest link (curb strike inboard, vertical at the kerb factor) ----
K.curbLateralCap_g = [NaN NaN];
try
    [hpF, hpR] = carHardpoints(car); tl = car.structure.compliance.linkTube_mm; D = tl(1); t = tl(2);
    A = pi / 4 * (D^2 - (D - 2 * t)^2); I = pi / 64 * (D^4 - (D - 2 * t)^4); Sy = getfield_or(getfield_or(car.structure, 'material', struct()), 'Sy_MPa', 435);
    Em = 205e3; r = sqrt(I / A); Cc = pi * sqrt(2 * Em / Sy);
    cor = {hpF, car.derived.sweepFront, 1; hpR, car.derived.sweepRear, 3};
    for a = 1:2
        hp = cor{a, 1}; d = deriveCornerGeometry(hp); sw = cor{a, 2};
        ok = sw.converged & isfinite(sw.wheelTravel); th = interp1(sw.wheelTravel(ok), sw.thetaL(ok), 0, 'linear', 'extrap');
        pose = solveCornerPose(hp, d, th, 0);
        Fz = K.factor(a) * Fz0(cor{a, 3});
        m0 = cornerMemberForces(hp, d, pose, [0 0 Fz]); m1 = cornerMemberForces(hp, d, pose, [0 -1 0]);   % -Y = inboard on the left
        nm = {'upperFront', 'upperRear', 'lowerFront', 'lowerRear', 'tieRod', 'pushrod'}; cap = inf;
        for q = 1:numel(nm)
            f0 = m0.members.(nm{q}); f1 = m1.members.(nm{q}); Ll = m0.members.lengths_mm.(nm{q});
            sl = Ll / r; if sl < Cc, scr = Sy - Sy^2 / (4 * pi^2 * Em) * sl^2; else, scr = pi^2 * Em / sl^2; end
            Ct = A * Sy; Cc_ = A * scr;                                   % tension / compression capacity (N)
            if f1 > 0, cap = min(cap, (Ct - f0) / f1); elseif f1 < 0, cap = min(cap, (-Cc_ - f0) / f1); end
        end
        K.curbLateralCap_g(a) = max(cap, 0) / Fz0(cor{a, 3});
    end
catch err
    K.curbLateralNote = err.message;
end
end
