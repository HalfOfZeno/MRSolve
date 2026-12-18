% n001: orientation for the novel-concepts study (read-only): baseline car build as in c050, model inventory
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; root = R0; cd(root);
NV = fullfile(R0, 'runs', '_dev', 'novel'); if ~isfolder(NV), mkdir(NV); end
F2 = fullfile(R0, 'runs', '_dev', 'frame2');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62; hot = r62.hot; carN = r62.car;
AD = fullfile(root,'runs','_dev','aero_revA'); Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch, end, end
mc = c2.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * hot; c2.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c2.mass.components = mc;
c2.geometry.hpFront = carN.geometry.hpFront; c2.geometry.hpRear = carN.geometry.hpRear;
carB = c2; save(fullfile(NV, 'baseline_MR003A.mat'), 'carB', 'ctx');
fprintf('mass %.2f kg\n', sum([mc.mass_kg]));
disp(fieldnames(carB)'); disp(carB.setup); disp(fieldnames(ctx)');
try, disp(ctx.scoringCar), catch, end
try, disp(carB.transient), catch e, disp(e.message), end
try, disp(carB.aero), catch, end
try, disp(carB.tires.verticalRate_Npmm), catch e, disp(e.message), end
veh = build_vehicle(carB); M = transientBuildModel(carB, veh);
fprintf('m %.2f ms %.2f mu %s Ixx %.1f Iyy %.1f Izz %.1f L %.3f a %.3f b %.3f tF %.3f tR %.3f h %.3f hs %.3f\n', M.m, M.ms, mat2str(round(M.mu,2)), M.Ixx, M.Iyy, M.Izz, M.L, M.a, M.b, M.tF, M.tR, M.h, M.hs);
i0 = round(-M.trvGrid0 / M.trvGridD) + 1; fprintf('kw at static [N/m] %s  MR F %.3f R %.3f  springs %g %g N/mm ARB %g %g Nm/deg\n', mat2str(round(M.kwTab(i0,:))), M.mrF0, M.mrR0, carB.setup.springRateFront_Npmm, carB.setup.springRateRear_Npmm, carB.setup.arbFront_NmPerDeg, carB.setup.arbRear_NmPerDeg);
iv = round(-M.vwGrid0 / M.vwGridD) + 1; dv = 5; cs = (M.FdTab(iv + dv, :) - M.FdTab(iv - dv, :)) / (2 * dv * M.vwGridD); fprintf('cs wheel (+-0.05 m/s secant) %s  kt %s ct %s\n', mat2str(round(cs)), mat2str(M.kt), mat2str(M.ct));
fprintf('compToeFy %s deg/N compCamFy %s  antiDive %.3f antiSquat %.3f antiLift %.3f  CLA %.3f CDA %.3f CoP %.3f  travelMax %s\n', mat2str(M.compToeFy, 4), mat2str(M.compCamFy, 4), M.antiDive, M.antiSquat, M.antiLift, M.CLA, M.CDA, M.CoP, mat2str(M.travelMax, 3));
fprintf('toeStatic %s  sigmaY %.3f sigmaX %.3f  lsd Sd %.3f Sc %.3f Tpre %.1f\n', mat2str(M.toeStatic), M.sigmaY, M.sigmaX, M.lsdSd, M.lsdSc, M.lsdTpre);
disp(carB.powertrain.driveline);
which fsScoreCar -all
which transientBuildModel -all
which steadyStateCore -all
which carCompliance -all
which aero_converged -all
