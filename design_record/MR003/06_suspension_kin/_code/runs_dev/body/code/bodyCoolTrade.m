function T = bodyCoolTrade(car, trace, sens, opts)
%BODYCOOLTRADE Shadow study (21 Nov 2026): radiator / duct / sidepod grid against the scorer's sensitivities.
%   T = bodyCoolTrade(car, trace, sens, opts)
%   trace  struct t, V of the design lap (slowest-average endurance course of the scorer)
%   sens   struct dPdCdA (points per m^2), dPdkg (points per kg) measured with fsScoreCar on the base car
%   opts   .Qreq_W (25e3), .fan (false), .grid (struct of vectors), .podRmass_kg (1.5, the closed right pod)
% Points estimate relative to the base car's placeholders (body CdA 0.50 is replaced by aeroBodyDrag in the
% floor / body study; here only the cooling-dependent rows move): dP = dPdCdA (CdA_cool + CdA_pods - CdA_pods0)
% + dPdkg (row mass + pod mass - 7.0 - podR0). The best rows are confirmed with fsScoreCar by the caller.
if nargin < 4, opts = struct(); end
Qreq = getfield_or(opts, 'Qreq_W', 25e3); useFan = getfield_or(opts, 'fan', false); mPodR = getfield_or(opts, 'podRmass_kg', 1.5);
G = getfield_or(opts, 'grid', struct('n', [1 2], 'Fd', [0.032 0.042 0.052], 'W', [0.22 0.26 0.30 0.33], 'H', 0.15:0.05:0.45, ...
    'rin', [0.35 0.6], 'rex', [0.30 0.45 0.60]));
bp0 = aeroBodyDefaults(car); podCAD = [bp0.pods.A_front_m2];
cd0 = aeroCoolingDefaults(); if useFan, cd0.fan.dp0_Pa = 250; cd0.mFixed_kg = cd0.mFixed_kg + 1.0; end
rows = {};
for n = G.n
for Fd = G.Fd
for W = G.W
for H = G.H
for rin = G.rin
for rex = G.rex
    cd = cd0; cd.core.Fd = Fd; cd.core.W = W; cd.core.H = H; Ac = W * H; cd.Ain_m2 = rin * Ac; cd.Aex_m2 = rex * Ac;
    d = aeroCoolingDesign(cd, n, trace.t, trace.V);
    for keepR = [true false]
        if n == 2 && ~keepR, continue, end
        podA = podCAD; podA(1) = max(podA(1), d.podFront_m2); inl = [cd.Ain_m2 0];
        if n == 2, podA(2) = max(podA(2), d.podFront_m2); inl(2) = cd.Ain_m2; end
        if ~keepR, podA(2) = 0; end
        CdApod = bp0.Cd_pod * sum(max(podA - inl, 0)) * (1 + bp0.kInterference);
        CdApod0 = bp0.Cd_pod * sum(podCAD) * (1 + bp0.kInterference);
        dm = d.mRow_kg - 7.0 - (~keepR) * mPodR;
        dP = sens.dPdCdA * (d.CdA_m2 + CdApod - CdApod0) + sens.dPdkg * dm;
        rows(end + 1, :) = {n, keepR, Fd, W, H, Ac, rin, rex, cd.Ain_m2, cd.Aex_m2, d.Qavg_W / 1e3, d.CdA_m2, CdApod, d.mRad_kg, d.mRow_kg, d.podFront_m2, d.Vf_ref, dP, d.Qavg_W >= Qreq}; %#ok<AGROW>
    end
end, end, end, end, end, end
T = cell2table(rows, 'VariableNames', {'n', 'keepPodR', 'Fd_m', 'W_m', 'H_m', 'Aface_m2', 'rin', 'rex', 'Ain_m2', 'Aex_m2', 'Qavg_kW', ...
    'CdAcool_m2', 'CdApods_m2', 'mRad_kg', 'mRow_kg', 'podFront_m2', 'Vface20_mps', 'dPts', 'ok'});
T = sortrows(T, 'dPts', 'descend');
end
