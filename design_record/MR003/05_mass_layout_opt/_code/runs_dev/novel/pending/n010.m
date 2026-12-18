% n010: full fsScoreCar ('qss', sealed ctx) of the concept variants the QSS longitudinal shadow / existing car fields can price:
% brake-bias migration, DRS, shift cut, differential strategy, anti-roll-bar setting range
if ~exist('biasTab', 'var') || ~isfield(AE, 'front'), error('n010: n009 did not finish (biasTab / AE.front missing).'); end
c0 = carB; cars = {c0}; lab = {'baseline MR003A (QSS shadow installed)'}; op = {struct()};
c = c0; c.novel.brakeBiasIdeal = true; cars{end + 1} = c; lab{end + 1} = 'brake bias ideal everywhere (bound)'; op{end + 1} = struct();
c = c0; c.novel.brakeBiasVsDecel = biasTab; cars{end + 1} = c; lab{end + 1} = 'brake bias scheduled on decel'; op{end + 1} = struct();
c = c0; c.setup.brakeBiasFront = 0.64; cars{end + 1} = c; lab{end + 1} = 'brake bias fixed 0.64'; op{end + 1} = struct();
c = c0; c.setup.brakeBiasFront = 0.70; cars{end + 1} = c; lab{end + 1} = 'brake bias fixed 0.70'; op{end + 1} = struct();
c = c0; c.novel.drs = struct('aero', AE.front, 'frac', 1, 'ayMax_mps2', Inf); cars{end + 1} = c; lab{end + 1} = 'DRS bound: RW removed, any ay'; op{end + 1} = struct();
c = c0; c.novel.drs = struct('aero', AE.front, 'frac', 1, 'ayMax_mps2', 3); cars{end + 1} = c; lab{end + 1} = 'DRS RW removed, ay < 3 m/s2'; op{end + 1} = struct();
c = c0; c.novel.drs = struct('aero', AE.front, 'frac', 0.5, 'ayMax_mps2', 3); cars{end + 1} = c; lab{end + 1} = 'DRS half of RW, ay < 3 m/s2'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.shift_cut_s = 0.03; cars{end + 1} = c; lab{end + 1} = 'shift cut 0.03 s (base 0.05)'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.shift_cut_s = 0.08; cars{end + 1} = c; lab{end + 1} = 'shift cut 0.08 s'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.diff_type = 'open'; cars{end + 1} = c; lab{end + 1} = 'diff open'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.diff_type = 'spool'; cars{end + 1} = c; lab{end + 1} = 'diff spool'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.diff_torque_bias_ratio = 1.5; cars{end + 1} = c; lab{end + 1} = 'lsd TBR 1.5 (base 2.5)'; op{end + 1} = struct();
c = c0; c.powertrain.driveline.diff_torque_bias_ratio = 4.0; cars{end + 1} = c; lab{end + 1} = 'lsd TBR 4.0'; op{end + 1} = struct();
cp = [45 60 0; 45 60 30; 30 60 0; 60 30 0];
for k = 1:size(cp, 1)
    c = c0; c.powertrain.driveline.diff_type = 'clutchpack'; c.powertrain.driveline.lsd.rampDrive_deg = cp(k, 1); c.powertrain.driveline.lsd.rampCoast_deg = cp(k, 2); c.powertrain.driveline.lsd.preload_Nm = cp(k, 3);
    cars{end + 1} = c; lab{end + 1} = sprintf('clutch pack %d/%d deg, preload %d N m', cp(k, :)); op{end + 1} = struct(); %#ok<SAGROW>
end
bx = [0 250 400];
for k = 1:numel(bx), cars{end + 1} = c0; lab{end + 1} = sprintf('bars held at [700 %d]', bx(k)); op{end + 1} = struct('barBox', [699 700; bx(k) bx(k) + 1]); end %#ok<SAGROW>
cars{end + 1} = c0; lab{end + 1} = 'bar box widened [0 1400; 0 700]'; op{end + 1} = struct('barBox', [0 1400; 0 700]);
nW = min(4, feature('numcores')); t0 = tic;
Rs2 = nvScoreSetO(cars, lab, ctx, fullfile(NV, 'n010_scores.mat'), nW, op);
fprintf('%d variants, %d workers, %.0f s\n', numel(cars), nW, toc(t0));
nvPrintSet(Rs2, lab, 1);
for k = 1:numel(Rs2), if Rs2{k}.ok, fprintf('%-38s per-event uncapped %s | stretch %s | ayMMM %.4f g | %.0f s\n', lab{k}, mat2str(round(Rs2{k}.uncappedPer, 2)), mat2str(round(Rs2{k}.stretchPer, 2)), Rs2{k}.ayMMM_g, Rs2{k}.sec); end, end
lab2 = lab; cars2 = cars; save(fullfile(NV, 'n010_cars.mat'), 'cars2', 'lab2');
