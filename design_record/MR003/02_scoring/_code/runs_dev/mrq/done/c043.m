% Turbo study (19 Nov 2026): MR003A + frame r6.1, NA baseline against turbo scenarios A-D, lap sim fsScoreCar (qss), both benchmarks
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; addpath(fullfile(root,'runs','_dev','turbo'),'-begin');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch, end, end
mc = c2.mass.components; n = {mc.name};
k = find(strcmp(n,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(n,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(n,'Chassis frame',13)); mc(k).mass_kg = 30.04; c2.chassis.torsionalStiffness_NmPerDeg = 826.2; c2.mass.components = mc;
ke = find(strcmp(n,'Exhaust')); fprintf('Exhaust lump: %.2f kg at [%g %g %g]\n', mc(ke).mass_kg, mc(ke).x_mm, mc(ke).y_mm, mc(ke).z_mm);
ep = c2.powertrain.engine; rpm = (3000:250:15250)'; TNA = engine_torque_restricted(rpm, ep);
base = struct('pManCap_Pa', 1.5e5, 'torqueCap_Nm', inf, 'etaC', 0.65, 'etaTM', 0.60, 'epsIC', 0.70, 'dpIC_Pa', 5e3, 'T3_K', 1150, 'p4_Pa', 1.05e5, ...
              'pulse', ep.pulse_factor, 'indEff', 0.95, 'turbFlow_kgps', 9 / 132.277, 'flowFrac', 0.98);
tpA = base; tpA.pManCap_Pa = 1.3e5; tpA.indEff = 1.00; tpB = base; tpC = base; tpC.pManCap_Pa = 1.8e5; tpC.indEff = 0.92; tpD = base; tpD.pulse = 1.0;
RUN = struct('name', {'NA baseline', 'A 1.3 bar CR12 +10 kg', 'B 1.5 bar CR10 +10 kg', 'C 1.8 bar CR9 +10 kg', 'D = B steady flow +10 kg', 'B +0 kg (power only)', 'B +10 kg, final drive 3.5'}, ...
             'tp', {[], tpA, tpB, tpC, tpD, tpB, tpB}, 'dm', {0, 10, 10, 10, 10, 0, 10}, 'fd', {4, 4, 4, 4, 4, 4, 3.5});
fid = fopen(fullfile(root,'runs','_dev','turbo','turbo_scores.txt'),'w'); RES = struct([]);
for r = 1:numel(RUN)
    c = c2; t0 = tic;
    if ~isempty(RUN(r).tp)
        [T, d] = turboTorque(rpm, ep, RUN(r).tp); c.powertrain.engine.torqueScale = struct('rpm', rpm, 'scale', T ./ max(TNA, 1));
        [Tm, it] = max(T); P = T .* rpm * pi / 30e3; [Pm, ip] = max(P); cur = sprintf('%.1f Nm @ %d, %.1f kW @ %d', Tm, rpm(it), Pm, rpm(ip));
    else, T = TNA; P = T .* rpm * pi / 30e3; [Tm, it] = max(T); [Pm, ip] = max(P); cur = sprintf('%.1f Nm @ %d, %.1f kW @ %d', Tm, rpm(it), Pm, rpm(ip));
    end
    if RUN(r).dm > 0
        m2 = c.mass.components; e = m2(ke); e.name = 'Turbo system (study)'; e.mass_kg = RUN(r).dm; e.x_mm = 1200; e.y_mm = -150; e.z_mm = 300;
        if isfield(e,'Ixx_kgm2'), e.Ixx_kgm2 = 0; e.Iyy_kgm2 = 0; e.Izz_kgm2 = 0; end
        m2(end + 1) = e; c.mass.components = m2;
    end
    c.powertrain.driveline.final_drive = RUN(r).fd;
    try
        S = fsScoreCar(c, ctx, 'qss');
        L = sprintf('%-28s | %s | MAIN capped %.2f uncapped %.2f %s | FSG capped %.2f uncapped %.2f %s | times %s | %.0f s', RUN(r).name, cur, ...
            S.pointsCapped.total, S.pointsUncapped.total, mat2str(round(S.pointsUncapped.perEvent, 1)), S.stretch.pointsCapped.total, S.stretch.pointsUncapped.total, ...
            mat2str(round(S.stretch.pointsCapped.perEvent, 1)), mat2str(round(S.times(:)', 3)), toc(t0));
        RES(r).S = S; RES(r).name = RUN(r).name; RES(r).T = T; RES(r).rpm = rpm;
    catch e2
        L = sprintf('%-28s | ERROR %s', RUN(r).name, e2.message);
    end
    fprintf('%s\n', L); fprintf(fid, '%s\n', L);
end
fclose(fid); save(fullfile(root,'runs','_dev','turbo','turbo_scores.mat'), 'RES', 'RUN', 'rpm', 'TNA'); cd(root);
