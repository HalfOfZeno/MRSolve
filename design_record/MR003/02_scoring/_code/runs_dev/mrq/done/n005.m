% n005: full fsScoreCar ('qss', sealed context FS2027_ctx_v2c) of the baseline and the steady-state-visible concept variants
c0 = carB; cars = {c0}; lab = {'baseline MR003A'};
for v = [0.1 0.3 -0.1 -0.3]                                % rear compliance steer, deg/kN (+ = loaded wheel toes IN)
    c = c0; c.novel.rearToePerFy_degPerN = v * 1e-3; cars{end + 1} = c; lab{end + 1} = sprintf('rear compliance steer %+.1f deg/kN', v); %#ok<SAGROW>
end
hs = [20 0; 0 20; 20 20; 57 57];                           % third element, per-wheel heave rate N/mm [front rear]
for k = 1:size(hs, 1)
    c = c0; c.novel.heaveRateF_Npmm = hs(k, 1); c.novel.heaveRateR_Npmm = hs(k, 2); cars{end + 1} = c; lab{end + 1} = sprintf('third spring +%d / +%d N/mm', hs(k, 1), hs(k, 2)); %#ok<SAGROW>
end
c = c0; f = 1.01; c.tires.pDy1 = f * c.tires.pDy1; c.tires.pDy2 = f * c.tires.pDy2; c.tires.muy0 = f * c.tires.muy0; cL = c;
c.tires.pDx1 = f * c.tires.pDx1; c.tires.pDx2 = f * c.tires.pDx2; c.tires.mux0 = f * c.tires.mux0;
cars{end + 1} = c; lab{end + 1} = 'peak grip x 1.01 (lat + long)'; cars{end + 1} = cL; lab{end + 1} = 'peak grip x 1.01 (lateral only)';
c = c0; fnm = fieldnames(c.aero.maps); for k = 1:numel(fnm), c.aero.maps.(fnm{k}).CdA = 0.9 * c.aero.maps.(fnm{k}).CdA; end, cars{end + 1} = c; lab{end + 1} = 'CdA x 0.90 everywhere (DRS upper bound basis)';
c = c0; mc = c.mass.components; k = find(strncmp({mc.name}, 'Chassis frame', 13)); mc(k).mass_kg = mc(k).mass_kg + 2; c.mass.components = mc; cars{end + 1} = c; lab{end + 1} = 'sprung mass +2 kg (frame row)';
c = c0; c.novel.antiDiveFront = 0.40; cars{end + 1} = c; lab{end + 1} = 'anti-dive 40 % (QSS platform; base 19.8 %)';
c = c0; c.novel.antiDiveFront = 0.0; cars{end + 1} = c; lab{end + 1} = 'anti-dive 0 %';
c = c0; c.novel.antiSquatRear = 0.50; cars{end + 1} = c; lab{end + 1} = 'anti-squat 50 % (base 25.1 %)';
nW = min(4, feature('numcores')); t0 = tic;
Rs = nvScoreSet(cars, lab, ctx, fullfile(NV, 'n005_scores.mat'), nW);
fprintf('%d variants, %d workers, %.0f s\n', numel(cars), nW, toc(t0));
nvPrintSet(Rs, lab, 1);
for k = 1:numel(Rs), if Rs{k}.ok, fprintf('%-34s per-event uncapped %s | stretch %s | ayMMM %.4f g | %.0f s | %s\n', lab{k}, mat2str(round(Rs{k}.uncappedPer, 2)), mat2str(round(Rs{k}.stretchPer, 2)), Rs{k}.ayMMM_g, Rs{k}.sec, strjoin(Rs{k}.warnings, ' ; ')); end, end
labS = lab; carsS = cars; save(fullfile(NV, 'n005_cars.mat'), 'carsS', 'labS');
