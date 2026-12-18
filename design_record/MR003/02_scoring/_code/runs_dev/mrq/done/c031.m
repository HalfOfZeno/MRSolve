% MR003A full-car score with the frame options (19 Nov 2026, reads only): rev A map (FW90 M/M) + rev A wing masses + frame mass (tube + gusset pairs) and K
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
V = {'frame r6   (32.40 kg, K 1107)', 32.40, 1106.6; 'frame r6.1 lightest legal (30.04 kg, K 826)', 30.04, 826.2; 'candidate (b) points-best (30.79 kg, K 1102)', 30.79, 1101.5; 'r6.1 with K engine-out (30.04 kg, K 659)', 30.04, 658.5};
fid = fopen(fullfile(root,'runs','_dev','cadpack','score_MR003A_frames.txt'),'w');
for i = 1:size(V,1)
  c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch, end, end
  mc = c2.mass.components; n = {mc.name};
  k = find(strcmp(n,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(n,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
  k = find(strncmp(n,'Chassis frame',13)); mc(k).mass_kg = V{i,2}; c2.chassis.torsionalStiffness_NmPerDeg = V{i,3}; c2.mass.components = mc;
  try, t0 = tic; S = fsScoreCar(c2, ctx, 'qss'); pu = S.pointsUncapped; pc = S.pointsCapped;
    ln = sprintf('%-48s uncapped %.2f capped %.2f car mass %.2f kg events %s (%.0f s)', V{i,1}, pu.total, pc.total, sum([mc.mass_kg]), mat2str(round(pu.perEvent,1)), toc(t0));
  catch e, ln = sprintf('%-48s ERROR %s', V{i,1}, e.message); end
  fprintf(fid, '%s\n', ln); fprintf('%s\n', ln);
end
fclose(fid); cd(root);
