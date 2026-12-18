function d = aeroCoolingDesign(cd, nRad, t_s, V_mps, Vref)
%AEROCOOLINGDESIGN Lap-averaged heat rejection, drag area and mass of nRad identical radiators (21 Nov 2026).
%
%   d = aeroCoolingDesign(cd, nRad, t_s, V_mps)      speed trace of the design lap (time t_s, speed V_mps)
%   d = aeroCoolingDesign(cd, nRad, t_s, V_mps, Vref)   CdA quoted at Vref (default 20 m/s)
% Heat balance over the lap (the coolant and engine mass, ~30 kJ/K, smooth the in-lap swings to about +-1 K):
%   Q_avg = (1 / T) int Q(V(t)) dt   >= the engine's average heat rejection   (lead: 20-25 kW at 40-45 C)
% evaluated on a 12-point speed table and interpolated along the trace.
% OUTPUT d: .Qavg_W, .Qmin_W (at the lap's lowest speed), .CdA_m2 (all radiators, at Vref), .CdAavg_m2 (q-weighted over
%   the lap), .mRad_kg (cores + tanks + water in them, all radiators), .mRow_kg ('Radiator + cooling' mass row:
%   mFixed + mRad), .podFront_m2 (frontal area one pod needs around its leaned core), .table (V, Q, D, Vf)
if nargin < 5 || isempty(Vref), Vref = 20; end
Vt = linspace(max(min(V_mps), 1), max(V_mps), 12)';
Q = zeros(size(Vt)); D = Q; Vf = Q;
for k = 1:numel(Vt), r = aeroCoolingDuct(Vt(k), cd); Q(k) = r.Q; D(k) = r.D; Vf(k) = r.Vf; end
t = t_s(:); V = V_mps(:); dt = diff(t); Vm = 0.5 * (V(1:end-1) + V(2:end));
Ql = interp1(Vt, Q, Vm, 'pchip'); Dl = interp1(Vt, D, Vm, 'pchip');
rho = 101325 / (287.05 * cd.Tamb_K);
d = struct();
d.Qavg_W = nRad * sum(Ql .* dt) / sum(dt);
d.Qmin_W = nRad * Q(1);
rr = aeroCoolingDuct(Vref, cd); d.CdA_m2 = nRad * rr.CdA; d.Vf_ref = rr.Vf; d.Vex_ref = rr.Vex; d.mdot_ref = nRad * rr.mdot;
d.CdAavg_m2 = nRad * sum(Dl .* Vm .* dt) / sum(0.5 * rho * Vm.^3 .* dt);
c = cd.core; Tp = c.Fl + c.Dm; Af = c.W * c.H;
finV = (c.Fd * c.Fl / (Tp * c.Fp)) * c.df;                     % fin volume per face area (one fin sheet per pitch)
tubeV = 2 * (c.Fd + c.Dm) * c.tw / Tp;                         % tube wall volume per face area
watV = (c.Dm - 2 * c.tw) * (c.Fd - 2 * c.tw) / Tp;             % water in the tubes per face area
tank = 2 * (2 * (0.05 + 0.04) * c.H * 1.5e-3 * 2700 + 0.05 * 0.04 * c.H * 0.6 * 965);   % two end tanks + their water
d.mRad_kg = nRad * (Af * (2700 * (finV + tubeV) + 965 * watV) + tank);
d.mRow_kg = cd.mFixed_kg + d.mRad_kg;
d.podFront_m2 = (c.W + 0.03) * (c.H * cosd(cd.lean_deg) + c.Fd * sind(cd.lean_deg) + 0.03);
d.table = table(Vt, Q * nRad, D * nRad, Vf, 'VariableNames', {'V_mps', 'Q_W', 'D_N', 'Vface_mps'});
d.nRad = nRad; d.Aface_m2 = nRad * Af; d.cd = cd;
end
