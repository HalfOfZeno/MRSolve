function tests = test_road_psd
%TEST_ROAD_PSD Random road input (8 Nov 2026): the synthesised profile carries
% exactly the target PSD integral, the left/right coherence is the specified
% one, kerbs land where asked, the analytic quarter car matches a time-domain
% integration, the grip factor matches its closed form, and the 36-state
% model reads the road with the wheelbase delay. DESIGN.md sec 4.
tests = functiontests(localfunctions);
end

function testPsdIntegralMatchesTargetRms(testCase)
rp = roadProfilePSD(struct('track_m', 1.2, 'Phi0_m3', 1e-6, 'seed', 4));
verifyEqual(testCase, rp.rmsL, rp.rmsTarget, 'RelTol', 1e-9);              % both tracks carry the PSD exactly
verifyEqual(testCase, rp.rmsR, rp.rmsTarget, 'RelTol', 1e-9);
% w = 2: int Phi0 Omega0^2 Omega^-2 dOmega = Phi0 Omega0^2 (1/Om_lo - 1/Om_hi) (Heissing eq 2.144 integrated)
an = sqrt(1e-6 * (1 / (2 * pi * 0.011) - 1 / (2 * pi * 2.83)));
verifyEqual(testCase, rp.rmsTarget, an, 'RelTol', 0.03);                   % discrete bins vs the integral
% the PSD scales with Phi0: 4x the class -> 2x the RMS
rp4 = roadProfilePSD(struct('track_m', 1.2, 'Phi0_m3', 4e-6, 'seed', 4));
verifyEqual(testCase, rp4.rmsL / rp.rmsL, 2, 'RelTol', 1e-9);
end

function testCoherence(testCase)
verifyEqual(testCase, roadCoherence(1e-6, 1.2), 1, 'AbsTol', 1e-6);         % long waves: both tracks alike
verifyLessThan(testCase, roadCoherence(2 * pi / 0.5, 1.2), 1e-3);           % short waves: independent
verifyEqual(testCase, roadCoherence(1, 1.2, 'isotropic', 2), 1.2 * besselk(1, 1.2), 'RelTol', 1e-12);   % w = 2: z K1(z)
rp = roadProfilePSD(struct('track_m', 1.2, 'seed', 9));
N = numel(rp.zL) - 1; ZL = fft(rp.zL(1:N)); ZR = fft(rp.zR(1:N));
k = 2:(N/2); band = rp.Omega >= 2 * pi * 0.011 & rp.Omega <= 2 * pi * 2.83;
co = real(ZL(k) .* conj(ZR(k))) ./ abs(ZL(k)).^2;
verifyEqual(testCase, co(band), rp.coherence(band), 'AbsTol', 1e-9);       % the co-spectrum ratio IS the coherence
end

function testKerbOnOneSide(testCase)
kb = struct('s_m', 100, 'side', 'L', 'height_m', 0.025, 'length_m', 1.0);
r0 = roadProfilePSD(struct('track_m', 1.2, 'Phi0_m3', 0, 'seed', 1));
r1 = roadProfilePSD(struct('track_m', 1.2, 'Phi0_m3', 0, 'seed', 1, 'kerbs', kb));
verifyEqual(testCase, max(r1.zL - r0.zL), 0.025, 'AbsTol', 1e-4);
verifyEqual(testCase, max(abs(r1.zR - r0.zR)), 0, 'AbsTol', 1e-12);
[~, i] = max(r1.zL); verifyEqual(testCase, (i - 1) * r1.dx, 100.5, 'AbsTol', r1.dx);
verifyError(testCase, @() roadProfilePSD(struct('track_m', 1.2, 'kerbs', struct('s_m', 1e4))), 'roadProfilePSD:kerb');
end

function testQuarterCarAgainstTimeDomain(testCase)
qc = struct('ms', 60, 'mu', 12, 'ks', 30e3, 'cs', 1500, 'kt', 140e3, 'ct', 300);
rp = roadProfilePSD(struct('track_m', 1.2, 'seed', 3));
V = 15;
Q = quarterCarRoadHolding(qc, rp, V);
x = (0:numel(rp.zL) - 1) * rp.dx;
f = @(t, y) qcRhs(t, y, qc, V, x, rp.zL, rp.dzL);
[t, y] = ode45(f, [0 26], [0 0 0 0], odeset('MaxStep', 1e-3, 'RelTol', 1e-6));
keep = t > 2;
xx = mod(V * t(keep), x(end));
Ft = qc.kt * (interp1(x, rp.zL, xx) - y(keep, 2)) + qc.ct * (V * interp1(x, rp.dzL, xx) - y(keep, 4));
% uniform-time RMS (ode45 steps are not uniform)
tt = t(keep); w = [diff(tt); 0];
rmsTD = sqrt(sum(w .* (Ft - sum(w .* Ft) / sum(w)).^2) / sum(w)) / ((qc.ms + qc.mu) * 9.81);
verifyEqual(testCase, rmsTD, Q.ratio, 'RelTol', 0.10);                     % one 390 m realisation vs the expectation
verifyGreaterThan(testCase, quarterCarRoadHolding(qc, rp, 25).ratio, Q.ratio);   % faster -> more wheel-load fluctuation
end

function testGripFactor(testCase)
tp = tire_params_prior();
Fz = [500 800 1200]; r = 0.15;
f = roadGripFactor(tp, Fz, r);
cf = 1 + tp.pDy2 * (r * Fz).^2 ./ (tp.Fz0 * tire_peak_forces(Fz, tp));      % exact for the quadratic mu(Fz) Fz
verifyEqual(testCase, f, cf, 'RelTol', 1e-6);
verifyLessThan(testCase, f, 1);                                             % Heissing sec 2.6.1: fluctuation costs grip
verifyEqual(testCase, roadGripFactor(tp, 800, 0), 1, 'AbsTol', 1e-12);
end

function testTransientReadsRoadWithWheelbaseDelay(testCase)
car = carDefault(); car.transient.unsprungDof = true;
veh = build_vehicle(car);
M0 = transientBuildModel(car, veh);
rp = roadProfilePSD(struct('track_m', 0.5 * (M0.tF + M0.tR), 'seed', 5));
car.transient.roadPSD = rp;
M = transientBuildModel(car, veh);
x = zeros(M.nStates, 1); x(1) = 50; x(4) = 15; x(13:16) = 15 / M.R; x(25:28) = 60;
[~, o] = transientDerivs(x, [0 0 0 3 0 0 0], M);
xg = 50 + M.x;                                                              % wheel ground x (heading 0): front a, rear -b
wl = min(max(0.5 + M.y / rp.track, 0), 1);
xq = (0:numel(rp.zL) - 1) * rp.dx;
zExp = wl .* interp1(xq, rp.zL, xg) + (1 - wl) .* interp1(xq, rp.zR, xg);
verifyEqual(testCase, o.zr, zExp, 'AbsTol', 1e-9);
% the rear-left wheel at X reads what the front-left read a wheelbase earlier
x2 = x; x2(1) = 50 - M.L; [~, o2] = transientDerivs(x2, [0 0 0 3 0 0 0], M);
verifyEqual(testCase, o2.zr(1), interp1(xq, rp.zL, 50 - M.L + M.a) * wl(1) + (1 - wl(1)) * interp1(xq, rp.zR, 50 - M.L + M.a), 'AbsTol', 1e-9);
verifyEqual(testCase, o.zr(3), interp1(xq, rp.zL, 50 - M.b) * wl(3) + (1 - wl(3)) * interp1(xq, rp.zR, 50 - M.b), 'AbsTol', 1e-9);
% a road on the rigid-unsprung model is a loud error
c2 = car; c2.transient.unsprungDof = false;
verifyError(testCase, @() transientBuildModel(c2, veh), 'transientBuildModel:roadNeedsUnsprung');
end

function testRoughRoadSevenDof(testCase)
car = carDefault();
out = maneuverRoughRoad(car, struct('V_mps', 15, 'distance_m', 150, 'useMex', false));
verifyTrue(testCase, all(isfinite(out.ratio)) && all(out.ratio > 0));
verifyEqual(testCase, out.ratio, out.quarterCar, 'RelTol', 0.25);          % full car vs four quarter cars (DESIGN 4.5)
verifyTrue(testCase, all(out.gripFactor < 1 & out.gripFactor > 0.95));
end

function dy = qcRhs(t, y, qc, V, x, z, dz)
xx = mod(V * t, x(end));
zr = interp1(x, z, xx); zrd = V * interp1(x, dz, xx);
Fs = qc.ks * (y(2) - y(1)) + qc.cs * (y(4) - y(3));
Ft = qc.kt * (zr - y(2)) + qc.ct * (zrd - y(4));
dy = [y(3); y(4); Fs / qc.ms; (Ft - Fs) / qc.mu];
end
