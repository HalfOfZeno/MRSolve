% MR003A estimate (17 Nov 2026, shadow, reads only): rev A map + rev A wing masses + r5 frame mass / K on the F04F + R05A car.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(root); setup;
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Q = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Q.out.car;
C = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); f = fieldnames(C); ctx = C.(f{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
% label, FW hole, wing masses (true = rev A 2.36 kg at (-600,160) / 4.10 kg at (1766,817)), frame kg (tube + gussets), K
V = {'B map + rev A wing masses, frame as scored (35.55 kg, K 795)', 'M', true, NaN, NaN; 'C = B + frame r5b (30.92 + 1.37 kg, K 891)', 'M', true, 32.29, 891.1; 'D = B + frame r5a (34.87 + 2.09 kg, K 1123)', 'M', true, 36.96, 1123.4; 'E = C with FW hole H', 'H', true, 32.29, 891.1};
fid = fopen(fullfile(AD,'score_MR003A_estimate.txt'),'w'); rows = cell(size(V,1), 8);
for i = 1:size(V,1)
  c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, V{i,2}, 'M'); catch, end, end
  mc = c2.mass.components; n = {mc.name};
  if V{i,3}, k = find(strcmp(n,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; mc(k).tag = 'aero r1'; k = find(strcmp(n,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817; mc(k).tag = 'aero r1'; end
  if ~isnan(V{i,4}), k = find(strncmp(n,'Chassis frame',13)); mc(k).mass_kg = V{i,4}; c2.chassis.torsionalStiffness_NmPerDeg = V{i,5}; end
  c2.mass.components = mc;
  try, t0 = tic; S = fsScoreCar(c2, ctx, 'qss'); pu = S.pointsUncapped; pc = S.pointsCapped; rows(i,:) = {V{i,1}, pu.total, pc.total, S.bars(1), S.bars(2), sum([mc.mass_kg]), toc(t0), mat2str(round(pu.perEvent,1))};
    fprintf(fid,'%-62s uncapped %.2f capped %.2f bars [%g %g] mass %.2f kg events %s\n', V{i,1}, pu.total, pc.total, S.bars(1), S.bars(2), sum([mc.mass_kg]), mat2str(round(pu.perEvent,1)));
  catch e, fprintf(fid,'%-62s ERROR %s\n', V{i,1}, e.message); end
end
fclose(fid); T = cell2table(rows, 'VariableNames', {'variant','uncapped','capped','barF','barR','mass_kg','sec','events'}); save(fullfile(AD,'score_MR003A_estimate.mat'),'T');
