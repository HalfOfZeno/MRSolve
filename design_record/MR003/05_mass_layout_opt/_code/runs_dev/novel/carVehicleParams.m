function p = carVehicleParams(car)
%CARVEHICLEPARAMS SHADOW (runs/_dev/novel, 20 Nov 2026) of car/carVehicleParams.m for the novel-concepts study.
% Calls the tracked function (carVehicleParams_nvOrig, copied by nvInstall.m) and adds the THIRD (heave) element to the
% QSS: the wheel rate that heave_travel / aero_converged use is a HEAVE rate (both wheels of an axle move together under
% downforce and pitch), so a third spring of per-wheel heave rate k_h adds to it and to nothing else:
%   wheelRate_heave = k_c / MR_c^2 + 2 k_3 / MR_3^2            (Research/Heave_and_roll_decoupled_suspension, table 1;
%   K_phi unchanged (LLTD_front, roll gradient come from carDerive: corner springs + bars)   Peixoto FEUP eq 4.42)
%   car.novel.heaveRateF_Npmm / heaveRateR_Npmm   per-wheel heave rate added by the third element [N/mm] (= 2 k_3 / MR_3^2)
%   car.novel.antiDiveFront / antiSquatRear / antiLiftRear   override of the anti fractions the QSS uses (0..1)
% Without car.novel the output equals the tracked function exactly.
p = carVehicleParams_nvOrig(car);
nv = getfield_or(car, 'novel', struct());
if isfield(p, 'kin')
    p.kin.wheelRateF_Npmm = p.kin.wheelRateF_Npmm + getfield_or(nv, 'heaveRateF_Npmm', 0);
    p.kin.wheelRateR_Npmm = p.kin.wheelRateR_Npmm + getfield_or(nv, 'heaveRateR_Npmm', 0);
    f = {'antiDiveFront', 'antiSquatRear', 'antiLiftRear'};
    for k = 1:3, if isfield(nv, f{k}), p.kin.(f{k}) = nv.(f{k}); end, end
end
end
