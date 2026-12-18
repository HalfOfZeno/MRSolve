% e020: copy of /home/claude/aero2/revB/score_revB_job.m (paths already laptop paths; rev B maps are built in-job by a2Map from the PP parameters, so no map files are needed). Same-session rev A row added. Stops the queue at the end.
% MR003 aero rev B: suite score of the frozen candidate (NOT RUN: MATLAB was barred on 20 Nov). Shadow job; reads only; no local functions.
% Run in a file-queue MATLAB (runs\_dev\mrq\mrq_server.m) or any MATLAB session; needs runs\_dev\aero2\a2Map.m and a2Row.m.
% Expected map values (Python): static / (0,15) / (60,80) / (0,80) = 5.9676 1.7236 0.4528 | 6.2191 1.7938 0.4906 | 5.8177 1.6647 0.4227 | 5.9947 1.6288 0.4427
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); setup; A2 = fullfile(R0, 'runs', '_dev', 'aero2'); addpath(A2, '-begin');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(R0,'runs','_dev',sh{k}),'-begin'); end
E_ = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'r6p2_export_inputs.mat')); r62 = E_.r62; carN = E_.carN;
AD = fullfile(R0,'runs','_dev','aero_revA'); Qc = load(fullfile(R0,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(R0,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); famA = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c0 = car; mc = c0.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * r62.hot; c0.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c0.mass.components = mc;
c0.geometry.hpFront = carN.geometry.hpFront; c0.geometry.hpRear = carN.geometry.hpRear;
cA = c0; for cf = {'full','front','wings'}, try, cA.aero.maps.(cf{1}) = aeroMapSelect(famA, cf{1}, 90, 'M', 'M'); catch e_, fprintf('select %s: %s\n', cf{1}, e_.message); end, end
m0f = cA.aero.maps.full; m0w = cA.aero.maps.wings; UT_ = [1.90 0.16 0.45 0.07]; BD_ = [0.50 0.35]; PP = struct();
PP.RB.fw = struct('th',[-2.6 -1.3 0 1.3 2.6],'ClA',[0.9649 0.97592 0.98236 1.0017 1.0157],'CdAp',[0.067663 0.066912 0.067391 0.065782 0.066306],'CdAi',[0.1518 0.15263 0.15832 0.1626 0.16912],'xcp',[0.24804 0.24589 0.24457 0.24101 0.23832],'cx',0.47316,'dz',0.16056,'xle',-0.81916,'xlow',-0.73864,'b',1.420,'hcs',[0.08 0.1 0.112 0.13 0.15 0.171 0.2 0.24 0.27 0.3 0.35 0.4 0.5 0.6 0.8 1 1.5 2],'Ev',[3.3473 2.8439 2.629 2.3818 2.1772 2.0143 1.846 1.6812 1.5901 1.5176 1.4251 1.3567 1.263 1.2029 1.1319 1.0928 1.0469 1.028]);
PP.RB.rw = struct('th',[-3 -1.5 0 1.5],'ClA',[2.024 2.1237 2.2149 2.2813],'CdA',[0.45273 0.48774 0.52241 0.5507],'xcp',[0.30009 0.29146 0.28416 0.27839],'le_x',1.49090,'zc',0.90255); PP.RB.ut = UT_; PP.RB.body = BD_;
PP.RBraise.fw = struct('th',[-2.6 -1.3 0 1.3 2.6],'ClA',[0.9649 0.97592 0.98236 1.0017 1.0157],'CdAp',[0.067663 0.066912 0.067391 0.065782 0.066306],'CdAi',[0.1518 0.15263 0.15832 0.1626 0.16912],'xcp',[0.24804 0.24589 0.24457 0.24101 0.23832],'cx',0.47316,'dz',0.16056,'xle',-0.81916,'xlow',-0.73864,'b',1.420,'hcs',[0.08 0.1 0.112 0.13 0.15 0.171 0.2 0.24 0.27 0.3 0.35 0.4 0.5 0.6 0.8 1 1.5 2],'Ev',[3.3473 2.8439 2.629 2.3818 2.1772 2.0143 1.846 1.6812 1.5901 1.5176 1.4251 1.3567 1.263 1.2029 1.1319 1.0928 1.0469 1.028]);
PP.RBraise.rw = struct('th',[-3 -1.5 0 1.5],'ClA',[2.0917 2.1968 2.297 2.3691],'CdA',[0.4768 0.51402 0.55225 0.58301],'xcp',[0.31363 0.30435 0.29643 0.29029],'le_x',1.46836,'zc',0.91834); PP.RBraise.ut = UT_; PP.RBraise.body = BD_;
a2Row('revA FW90 M/M (same session, reference)', cA, ctx);
names = {'RB', 'RBraise'};
for q = 1:numel(names)
  P_ = PP.(names{q}); cq = cA; cq.aero.maps.full = a2Map(m0f, P_, 'full', 90, names{q}); cq.aero.maps.wings = a2Map(m0w, P_, 'wings', 90, names{q});
  mq = cq.aero.maps.full; iF = find(mq.hF_mm == 35); iR = find(mq.hR_mm == 45);
  fprintf('%s static %.4f %.4f %.4f | (0,15) %.4f %.4f %.4f | (60,80) %.4f %.4f %.4f | (0,80) %.4f %.4f %.4f\n', names{q}, mq.ClA(iF,iR), mq.CdA(iF,iR), mq.CoP(iF,iR), mq.ClA(1,1), mq.CdA(1,1), mq.CoP(1,1), mq.ClA(end,end), mq.CdA(end,end), mq.CoP(end,end), mq.ClA(1,end), mq.CdA(1,end), mq.CoP(1,end));
  a2Row(names{q}, cq, ctx);
end
% reference (a002 / b001, same car): rev A FW90 M/M 604.686 uncapped; A1 608.840; B125 607.634.
mrqStop = true;
