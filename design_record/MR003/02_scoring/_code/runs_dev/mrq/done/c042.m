root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; addpath(fullfile(root,'runs','_dev','turbo'),'-begin');
Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
disp(fieldnames(car.powertrain.engine)'); disp(car.powertrain.driveline);
mc = car.mass.components; disp(fieldnames(mc)'); n = {mc.name}; disp(n);
ep = car.powertrain.engine; if ~isfield(ep,'beta'), ep0 = engine_params_default(); fn = fieldnames(ep0); for k = 1:numel(fn), if ~isfield(ep, fn{k}), ep.(fn{k}) = ep0.(fn{k}); end, end, end
fprintf('beta %.3f pulse %.3f Cd %.3f eta_rec %.2f T0 %.0f isfc %.3f afr %.1f fuel %s d %.1f\n', ep.beta, ep.pulse_factor, ep.restrictor_Cd, ep.eta_rec, ep.ambient_T0_K, ep.isfc_kg_per_kWh, ep.afr, ep.fuel, ep.restrictor_d_mm);
rpm = (3000:500:15000)';
base = struct('pManCap_Pa', 1.5e5, 'torqueCap_Nm', inf, 'etaC', 0.65, 'etaTM', 0.60, 'epsIC', 0.70, 'dpIC_Pa', 5e3, 'T3_K', 1150, 'p4_Pa', 1.05e5, ...
              'pulse', ep.pulse_factor, 'indEff', 0.95, 'turbFlow_kgps', 9 / 132.277, 'flowFrac', 0.98);
SC = struct('name', {'A 1.3 bar, CR 12', 'B 1.5 bar, CR 10', 'C 1.8 bar, CR 9', 'D = B, steady restrictor flow'}, 'tp', {base, base, base, base});
SC(1).tp.pManCap_Pa = 1.3e5; SC(1).tp.indEff = 1.00; SC(3).tp.pManCap_Pa = 1.8e5; SC(3).tp.indEff = 0.92; SC(4).tp.pulse = 1.0;
TNA = engine_torque_restricted(rpm, ep); fprintf('\nNA  : peak %.1f Nm @ %d, %.1f kW @ %d\n', max(TNA), rpm(TNA == max(TNA)), max(TNA .* rpm * pi / 30) / 1000, rpm(find(TNA .* rpm == max(TNA .* rpm), 1)));
for s = 1:numel(SC)
    [T, d] = turboTorque(rpm, ep, SC(s).tp); P = T .* rpm * pi / 30 / 1000; SC(s).rpm = rpm; SC(s).T = T; SC(s).d = d;
    [Tm, it] = max(T); [Pm, ip] = max(P);
    fprintf('\n%s: peak %.1f Nm @ %d, %.1f kW @ %d | choked %.1f g/s, cap %.1f g/s, turbine nozzle %.2f cm2\n', SC(s).name, Tm, rpm(it), Pm, rpm(ip), d.mChoked * 1e3, d.mCap * 1e3, d.At_m2 * 1e4);
    fprintf('  rpm   T_NA  T_turbo  kW_NA kW_turbo  pMan_kPa  m_g/s  PRc  p1_kPa  Tman_C  p3_kPa  WG  corrFlow_lb/min  limit\n');
    for i = 1:numel(rpm)
        fprintf('%6d %5.1f %7.1f %6.1f %7.1f %9.1f %6.1f %5.2f %6.1f %6.0f %7.1f %3d %10.2f %8d\n', rpm(i), TNA(i), T(i), TNA(i) * rpm(i) * pi / 30e3, P(i), d.pMan(i) / 1e3, d.m(i) * 1e3, d.PRc(i), d.p1(i) / 1e3, d.Tman(i) - 273.15, d.p3(i) / 1e3, d.wgOpen(i), d.corrFlow_lbmin(i), d.limit(i));
    end
end
save(fullfile(root,'runs','_dev','turbo','turbo_curves.mat'), 'SC', 'rpm', 'TNA', 'ep', 'base');
