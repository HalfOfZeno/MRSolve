function [cC, info] = bodyBaseCar()
%BODYBASECAR Shadow helper (body / cooling / undertray study, 21 Nov 2026): the scored MR003A car RB_r6p3b, built with
% the SAME lines as runs/_dev/dash2/lap/job_lap_traces.m (record: 575.00 capped / 605.794 uncapped / FSG 413.571,
% times 3.824 4.779 69.095 66.895; run 20261120T100531_6178e2). Returns the car and the parts tables P_ of its rev B
% maps (info.P, info.m0f, info.m0w) so the maps can be rebuilt with other floor / body parts.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite';
A2 = fullfile(R0, 'runs', '_dev', 'aero2'); addpath(A2, '-begin');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(R0,'runs','_dev',sh{k}),'-begin'); end
E_ = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'r6p2_export_inputs.mat')); r62 = E_.r62; carN = E_.carN;
AD = fullfile(R0,'runs','_dev','aero_revA'); Qc = load(fullfile(R0,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
famA = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c0 = car; mc = c0.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * r62.hot; c0.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c0.mass.components = mc;
c0.geometry.hpFront = carN.geometry.hpFront; c0.geometry.hpRear = carN.geometry.hpRear;
cA = c0; for cf = {'full','front','wings'}, try, cA.aero.maps.(cf{1}) = aeroMapSelect(famA, cf{1}, 90, 'M', 'M'); catch, end, end
m0f = cA.aero.maps.full; m0w = cA.aero.maps.wings; P_ = struct();
P_.fw = struct('th',[-2.6 -1.3 0 1.3 2.6],'ClA',[0.9649 0.97592 0.98236 1.0017 1.0157],'CdAp',[0.067663 0.066912 0.067391 0.065782 0.066306],'CdAi',[0.1518 0.15263 0.15832 0.1626 0.16912],'xcp',[0.24804 0.24589 0.24457 0.24101 0.23832],'cx',0.47316,'dz',0.16056,'xle',-0.81916,'xlow',-0.73864,'b',1.420,'hcs',[0.08 0.1 0.112 0.13 0.15 0.171 0.2 0.24 0.27 0.3 0.35 0.4 0.5 0.6 0.8 1 1.5 2],'Ev',[3.3473 2.8439 2.629 2.3818 2.1772 2.0143 1.846 1.6812 1.5901 1.5176 1.4251 1.3567 1.263 1.2029 1.1319 1.0928 1.0469 1.028]);
P_.rw = struct('th',[-3 -1.5 0 1.5],'ClA',[2.024 2.1237 2.2149 2.2813],'CdA',[0.45273 0.48774 0.52241 0.5507],'xcp',[0.30009 0.29146 0.28416 0.27839],'le_x',1.49090,'zc',0.90255); P_.ut = [1.90 0.16 0.45 0.07]; P_.body = [0.50 0.35];
cB = cA; cB.aero.maps.full = a2Map(m0f, P_, 'full', 90, 'RB'); cB.aero.maps.wings = a2Map(m0w, P_, 'wings', 90, 'RB');
F3 = fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3b_final.mat');
L3 = load(F3, 'r63b'); r63 = L3.r63b; kg3 = r63.tubeKg + 0.08 * r63.hot; K3 = r63.R.K;
if abs(kg3 - 31.912) > 0.0006 || abs(K3 - 922.7) > 0.06
    error('bodyBaseCar:r63b', 'r63b gives frame %.4f kg / K %.2f, not 31.912 kg / 922.7.', kg3, K3);
end
cC = cB; mc3 = cC.mass.components; k = find(strncmp({mc3.name}, 'Chassis frame', 13)); mc3(k).mass_kg = kg3; cC.mass.components = mc3; cC.chassis.torsionalStiffness_NmPerDeg = K3;
info = struct('P', P_, 'm0f', m0f, 'm0w', m0w, 'hFW0', 90, 'record', struct('capped', 575.00, 'uncapped', 605.794, 'stretch', 413.571, 'times', [3.824 4.779 69.095 66.895]));
end
