% aero rev B study (19 Nov 2026): MR003A final car exactly as mrq c050 built it, rev A FW90 M/M; baseline score. Shadow, read-only on the repo.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); A2 = fullfile(R0, 'runs', '_dev', 'aero2'); addpath(A2, '-begin');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(R0,'runs','_dev',sh{k}),'-begin'); end
fprintf('pid %d, cores %d, %s\n', feature('getpid'), feature('numcores'), version);
E_ = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'r6p2_export_inputs.mat')); r62 = E_.r62; carN = E_.carN;
AD = fullfile(R0,'runs','_dev','aero_revA'); Qc = load(fullfile(R0,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(R0,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); famA = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c0 = car; mc = c0.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * r62.hot; c0.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c0.mass.components = mc;
c0.geometry.hpFront = carN.geometry.hpFront; c0.geometry.hpRear = carN.geometry.hpRear;
cA = c0; for cf = {'full','front','wings'}, cA.aero.maps.(cf{1}) = aeroMapSelect(famA, cf{1}, 90, 'M', 'M'); end
ap = cA.aero; fn = fieldnames(ap);
for i = 1:numel(fn), v = ap.(fn{i}); if isnumeric(v) && isscalar(v), fprintf('aero.%s = %g\n', fn{i}, v); elseif ischar(v), fprintf('aero.%s = %s\n', fn{i}, v); else, fprintf('aero.%s : %s %s\n', fn{i}, class(v), mat2str(size(v))); end, end
for i = 1:numel(mc), if any(strncmpi(mc(i).name, {'Front wing','Rear wing','Undertray','Chassis f'}, 9)), fprintf('mass row %-32s %.2f kg x %.0f z %.0f\n', mc(i).name, mc(i).mass_kg, mc(i).x_mm, mc(i).z_mm); end, end
fprintf('car mass %.2f kg, WB %.3f, tracks %.3f %.3f, tyre width %.4f\n', sum([mc.mass_kg]), c0.geometry.wheelbase_m, c0.geometry.trackFront_m, c0.geometry.trackRear_m, c0.geometry.tireSectionWidth_m);
disp(ctx); try, disp(ctx.events); catch, end
a2Row('revA FW90 M/M (baseline)', cA, ctx);
S0 = fsScoreCar(cA, ctx, 'qss'); disp(S0); try, disp(S0.stretch); catch, end
try, disp(fieldnames(S0.detail)); catch, end
