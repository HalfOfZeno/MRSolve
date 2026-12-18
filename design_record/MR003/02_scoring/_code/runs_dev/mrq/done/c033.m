% MR003A with frame r6.1: score against both benchmarks (19 Nov 2026): FS Alpe Adria 2026 CV winners (main) and FSG 2026 EV winners (stretch)
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch, end, end
mc = c2.mass.components; n = {mc.name};
k = find(strcmp(n,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(n,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(n,'Chassis frame',13)); mc(k).mass_kg = 30.04; c2.chassis.torsionalStiffness_NmPerDeg = 826.2; c2.mass.components = mc;
S = fsScoreCar(c2, ctx, 'qss'); en = ctx.eventNames; if iscell(en), en = strjoin(en, ' / '); end
fid = fopen(fullfile(root,'runs','_dev','cadpack','score_MR003A_r6p1_both.txt'),'w');
L = {sprintf('events: %s', char(en)), ...
     sprintf('MAIN  %s: Pmax %s | capped %.2f %s | uncapped %.2f %s', ctx.TminSource, mat2str(S.pointsCapped.Pmax), S.pointsCapped.total, mat2str(round(S.pointsCapped.perEvent,1)), S.pointsUncapped.total, mat2str(round(S.pointsUncapped.perEvent,1))), ...
     sprintf('STRETCH %s: Pmax %s | capped %.2f %s | uncapped %.2f %s', S.stretch.name, mat2str(S.stretch.Pmax), S.stretch.pointsCapped.total, mat2str(round(S.stretch.pointsCapped.perEvent,1)), S.stretch.pointsUncapped.total, mat2str(round(S.stretch.pointsUncapped.perEvent,1))), ...
     sprintf('times s [accel skidpad]: %s vs main Tmin %s, stretch Tmin %s', mat2str(round([S.times.acceleration S.times.skidpad],3)), mat2str(ctx.Tmin(1:2)), mat2str(S.stretch.Tmin(1:2)))};
for j = 1:numel(L), try, fprintf(fid,'%s\n',L{j}); fprintf('%s\n',L{j}); catch e, fprintf('line %d: %s\n', j, e.message); end, end
fclose(fid); disp(fieldnames(S)'); cd(root);
