% b006: smoke checks of the new shadow functions (no scoring)
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
% VLM free air, flat plate AR 6, 5 deg (Helmbold ~0.395)
x = linspace(0, 1, 11)'; z = 50 - x * tand(5); R = aeroVlmGround(x, z, 6, 24, struct('ground', false)); fprintf('VLM free-air CL %.4f\n', R.ClA / 6);
% floor at the r2-like default
fl = aeroFloorDefaults(); t0 = tic; [fl2, sh] = aeroFloorShape(fl); fprintf('shape: kSpan %.3f dxcp %.3f xcpVlm %.3f xcp1D %.3f ClAvlm %.3f (%.1f s)\n', sh.kSpan, sh.dxcp, sh.xcpVlm, sh.xcp1D, sh.ClAvlm, toc(t0));
[L, D, xc, zd, inf_] = aeroFloor(fl2, 35, 45); fprintf('floor r2-like at 35/45: ClA %.3f CdA %.4f xcp %.3f zD %.3f\n', L, D, xc, zd);
for k = 1:numel(inf_.zones{1}), zz = inf_.zones{1}(k); fprintf('  zone %s ClA %.3f CdA %.4f Cpt %.2f eta %.3f kred %.2f AR %.2f\n', zz.name, zz.ClA, zz.CdA, zz.Cpt, zz.eta, zz.kred, zz.AR); end
[HR_, HF_] = meshgrid([25 45 65], [15 35 55]); t0 = tic; L3 = aeroFloor(fl2, HF_, HR_); fprintf('floor grid (hF 15/35/55 x hR 25/45/65):\n'); disp(L3); fprintf('(%.2f s)\n', toc(t0));
% cooling
cd = aeroCoolingDefaults(); for V = [10 15 20 30], r = aeroCoolingDuct(V, cd); fprintf('cool V %g: Vf %.2f Q %.1f kW D %.2f N CdA %.4f Vex %.1f dP %.0f\n', V, r.Vf, r.Q / 1e3, r.D, r.CdA, r.Vex, r.dPcore); end
rc = aeroCoolingCore(5, cd.core); fprintf('core at 5 m/s face: Q %.1f kW dP %.0f Pa eps %.2f j %.4f f %.4f Re %.0f\n', rc.Q / 1e3, rc.dP, rc.eps, rc.j, rc.f, rc.ReLp);
r9 = L0.endurance{9}; dd = aeroCoolingDesign(cd, 1, r9.t, r9.V); fprintf('design (1 x 0.30 x 0.25): Qavg %.1f kW CdA %.4f mRad %.2f kg pod %.3f\n', dd.Qavg_W / 1e3, dd.CdA_m2, dd.mRad_kg, dd.podFront_m2);
B = aeroBodyDrag(car0); disp(B.rows(:, 1:3)); fprintf('body CdA %.4f z %.3f wheel share %.2f\n', B.CdA, B.z_m, B.wheelShare);
% bit-for-bit port check
m1 = aeroMapParts(info0.m0f, info0.P, 'full', 90, 'RB'); m2 = car0.aero.maps.full;
fprintf('port check full: max |dClA| %.3g |dCdA| %.3g |dCoP| %.3g |dzD| %.3g |dClAF| %.3g\n', max(abs(m1.ClA(:) - m2.ClA(:))), max(abs(m1.CdA(:) - m2.CdA(:))), max(abs(m1.CoP(:) - m2.CoP(:))), max(abs(m1.zDrag_m(:) - m2.zDrag_m(:))), max(abs(m1.ClA_F(:) - m2.ClA_F(:))));
m1 = aeroMapParts(info0.m0w, info0.P, 'wings', 90, 'RB'); m2 = car0.aero.maps.wings; fprintf('port check wings: %.3g %.3g %.3g\n', max(abs(m1.ClA(:) - m2.ClA(:))), max(abs(m1.CdA(:) - m2.CdA(:))), max(abs(m1.CoP(:) - m2.CoP(:))));
