function M = transientBuildModel(car, veh)
%TRANSIENTBUILDMODEL SHADOW (runs/_dev/novel, 20 Nov 2026) of lapsim/transient/transientBuildModel.m.
% Calls the tracked builder (transientBuildModel_nvOrig, copied by nvInstall.m) and applies the novel-concept terms of
% car.novel to the model struct. Without car.novel the model is the tracked one, field for field (so the compiled
% transientStep_mex / steadyStateCore_mex still accept it).
%
% 1. THIRD (HEAVE) ELEMENT  car.novel.heaveRateF_Npmm / heaveRateR_Npmm = k_h, per-wheel heave rate at the wheel [N/mm]
%    A heave element sees delta_3 = (z_L + z_R) and returns the same force to both wheels: F_L = F_R = k_h (z_L + z_R)/2.
%    Written with the model's existing elements (corner rate k_w on each wheel, bar K_arb [N m/rad] giving
%    F_L = -F_R = K_arb (z_L - z_R) / t^2):   k_w -> k_w + k_h,   K_arb -> K_arb - k_h t^2 / 2
%    gives F_L = k_h z_L - (k_h/2)(z_L - z_R) = k_h (z_L + z_R)/2  EXACTLY (linear element), with no new field, so the
%    compiled model runs it. Roll stiffness is unchanged: (k_w + k_h) t^2/2 + K_arb - k_h t^2/2 = k_w t^2/2 + K_arb.
%    (Milliken RCVD ch. 16 ride / roll rates; Research/Heave_and_roll_decoupled_suspension table "element displacement".)
% 2. KINEMATIC REAR ROLL / BUMP STEER  car.novel.rearBumpSteer_degPerMm: toe-out per mm of bump added to the rear toe
%    curve (toe-out positive, suite convention) - the kinematic form of passive rear steer (Milliken RCVD ch. 23).
% 3. REAR-WHEEL STEER  car.novel.rearSteerGain (delta_rear = gain x delta_front, + = in phase), limited to
%    car.novel.rearSteerMax_deg (default 6, FS 2027 T 2.8.11). Adds M.nvRearSteerGain / M.nvRearSteerMax: the compiled
%    step rejects the struct, so these cars run on the MATLAB path with the shadow transientDerivs (nvInstall.m).
% 4. PARALLEL CORNER INERTER  car.novel.inerterB_kg = [front rear] inertance at the wheel [kg] (b_wheel = b_device MR^2):
%    adds M.nvInerterB (1 x 4); the shadow transientDerivs couples the accelerations (36-state model only).
if nargin < 2, veh = []; end
M = transientBuildModel_nvOrig(car, veh);
if isempty(car) && ~isempty(veh), car = veh.car; end
nv = getfield_or(car, 'novel', struct());
kh = 1000 * [getfield_or(nv, 'heaveRateF_Npmm', 0), getfield_or(nv, 'heaveRateR_Npmm', 0)];   % N/m
if any(kh ~= 0)
    tg = (M.trvGrid0:M.trvGridD:-M.trvGrid0).' / 1000;                 % m, the builder's travel grid
    M.kwF = M.kwF + kh(1); M.kwR = M.kwR + kh(2);
    M.kwTab = M.kwTab + [kh(1) kh(1) kh(2) kh(2)];
    M.FkTab = M.FkTab + tg * [kh(1) kh(1) kh(2) kh(2)];
    M.KarbF = M.KarbF - kh(1) * M.tF^2 / 2; M.KarbR = M.KarbR - kh(2) * M.tR^2 / 2;
end
bs = getfield_or(nv, 'rearBumpSteer_degPerMm', 0);
if bs ~= 0
    tgmm = (M.trvGrid0:M.trvGridD:-M.trvGrid0).';
    M.toeR = M.toeR + bs * tgmm.'; M.toeTab(:, 3:4) = M.toeTab(:, 3:4) + bs * tgmm * [1 1];
end
if isfield(nv, 'rearSteerGain') && nv.rearSteerGain ~= 0
    M.nvRearSteerGain = nv.rearSteerGain; M.nvRearSteerMax = deg2rad(getfield_or(nv, 'rearSteerMax_deg', 6));
end
if isfield(nv, 'inerterB_kg') && any(nv.inerterB_kg ~= 0)
    b = nv.inerterB_kg; M.nvInerterB = [b(1) b(1) b(2) b(2)];
end
end
