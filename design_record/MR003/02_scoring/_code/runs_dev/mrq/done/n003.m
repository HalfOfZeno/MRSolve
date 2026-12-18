% n003: install the novel shadows; neutrality checks; model-struct checks; linear full-car model vs the suite's quarter car and 36-state run
M0 = M;                                                   % the tracked model of the baseline (n001, before the shadows)
nvInstall;
veh1 = build_vehicle(carB); M1 = transientBuildModel(carB, veh1);
fprintf('shadow neutral: model isequal %d, kin isequal %d, MEX ok %d, cores %d\n', isequal(M0, M1), isequal(veh.kin, veh1.kin), transientMexOk(M1), feature('numcores'));
cS = carB; cS.structure.compliance.model = 'rigid';       % as the scoring convention
cA = cS; cA.novel.rearToePerFy_degPerN = 0.2e-3; MA = transientBuildModel(cA); fprintf('rigid + rear 0.2 deg/kN: compToeFy %s  MEX %d\n', mat2str(MA.compToeFy, 4), transientMexOk(MA));
MS = transientBuildModel(cS); fprintf('rigid: compToeFy %s compCamFy %s\n', mat2str(MS.compToeFy, 4), mat2str(MS.compCamFy, 4));
cH = cS; cH.novel.heaveRateF_Npmm = 20; cH.novel.heaveRateR_Npmm = 10; vH = build_vehicle(cH); MH = transientBuildModel(cH, vH);
i0 = round(-MH.trvGrid0 / MH.trvGridD) + 1;
fprintf('heave 20/10: kin wheel rate %.2f %.2f (base %.2f %.2f); model kw %s Karb %.0f %.0f (base %.0f %.0f) roll K check F %.1f = %.1f; MEX %d; LLTD %.4f = %.4f\n', vH.kin.wheelRateF_Npmm, vH.kin.wheelRateR_Npmm, veh1.kin.wheelRateF_Npmm, veh1.kin.wheelRateR_Npmm, ...
    mat2str(round(MH.kwTab(i0, :))), MH.KarbF, MH.KarbR, MS.KarbF, MS.KarbR, MH.kwTab(i0, 1) * MH.tF^2 / 2 + MH.KarbF, MS.kwTab(i0, 1) * MS.tF^2 / 2 + MS.KarbF, transientMexOk(MH), vH.LLTD_front, veh1.LLTD_front);
cR = cS; cR.novel.rearSteerGain = -0.1; MR = transientBuildModel(cR); fprintf('RWS: fields %d %g, MEX %d (expected 0)\n', isfield(MR, 'nvRearSteerGain'), MR.nvRearSteerMax, transientMexOk(MR));
% ---- linear full car vs the suite quarter car (same fixed secant damping) and the statistical linearisation ----
road = struct('Phi0_m3', 1e-6, 'Omega0', 1, 'w', 2, 'band_cpm', [0.011 2.83], 'coherence', 'isotropic');
iv = round(-M1.vwGrid0 / M1.vwGridD) + 1; csSec = (M1.FdTab(iv + 5, :) - M1.FdTab(iv - 5, :)) / (10 * M1.vwGridD);
for Vt = [10 15 20]
    Lf = nvFullCarLinear(M1, Vt, road, struct('csFixed_Nspm', csSec([1 3])));
    Ls = nvFullCarLinear(M1, Vt, road, struct());
    qc = zeros(1, 4); for i = 1:4, Qq = quarterCarRoadHolding(struct('ms', M1.Ws(i) / M1.g, 'mu', M1.mu(i), 'ks', M1.kwTab(i0, i), 'cs', csSec(i), 'kt', M1.kt(i), 'ct', M1.ct(i), 'Fstat', Lf.Fz_N(i)), road, Vt); qc(i) = Qq.ratio; end
    fprintf('V %2d: Fz %s | ratio full-car fixed cs %s | suite quarter car %s | stat-lin %s cs %s vd rms %s | grip %s mean %.5f | ride rms %s mm pitch %.3f deg\n', Vt, mat2str(round(Lf.Fz_N)), mat2str(Lf.ratio, 3), mat2str(qc, 3), mat2str(Ls.ratio, 3), mat2str(round(Ls.cs_Nspm)), mat2str(Ls.rmsDamperVel_mps, 2), mat2str(Ls.gripFactor, 5), Ls.gripMean, mat2str(Ls.rmsRide_mm, 3), Ls.rmsPitch_deg);
end
disp(Ls.modes); Lm = nvFullCarLinear(M1, 15, road, struct('csFixed_Nspm', csSec([1 3]))); disp(Lm.modes);
% ---- the suite's own nonlinear 36-state run on the same road (15 m/s, 300 m) ----
t0 = tic; RR = maneuverRoughRoad(carB, struct('V_mps', 15, 'distance_m', 300)); fprintf('36-state rough road 15 m/s: ratio %s | its quarter car %s | grip %s | %.0f s\n', mat2str(RR.ratio, 3), mat2str(RR.quarterCar, 3), mat2str(RR.gripFactor, 5), toc(t0));
save(fullfile(NV, 'n003.mat'), 'M1', 'road', 'csSec', 'RR');
