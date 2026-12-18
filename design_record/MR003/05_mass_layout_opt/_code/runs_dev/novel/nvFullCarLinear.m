function R = nvFullCarLinear(M, V, road, nv)
%NVFULLCARLINEAR Linear 7-DOF ride model of the car on a random two-track road, in the frequency domain, with the
% suspension written as a NETWORK per corner so inerters, a third (heave) element and tuned mass dampers can be
% compared on the suite's own road-holding metric (SHADOW runs/_dev/novel, 20 Nov 2026).
% It is vd/road/quarterCarRoadHolding.m (Heissing & Ersoy 2011 sec 2.4.5.2 two-mass model, eq 2.143 / 2.202) extended to
% the whole car of lapsim/transient/transientDerivs.m (36-state model): sprung heave z, roll phi, pitch theta + four
% unsprung heaves, the same sign conventions, masses, wheel rates, bars, tyre rate / damping, the same road PSD
% (vd/road/roadProfilePSD.m: Phi(Omega) = Phi0 (Omega/Omega0)^-w, left / right coherence vd/road/roadCoherence.m, rear
% wheels a wheelbase later: Genta 1997 sec 6.9 wheelbase filtering).
%
%   R = nvFullCarLinear(M, V, road, nv)
%   M    transientBuildModel(car) (36- or 28-state; only the vertical data are read)
%   V    speed [m/s] (scalar);  road: struct Phi0_m3, Omega0, w, band_cpm, coherence ('isotropic' | 'exp' | ...), rho
%   nv   (all optional, WHEEL-side quantities, [front rear]):
%        .layout  'S1' spring || damper (default) | 'S3' + parallel inerter | 'S4' spring || (damper - inerter in series)
%                 | 'S5' as S4 with a centring spring k1 across the inerter      (Smith & Wang 2004, fig. 5 layouts)
%        .b_kg [bF bR] inertance at the wheel, .k1_Npm [F R] centring spring at the wheel
%        .heave   struct k_Npm, c_Nspm, b_kg ([F R], per-wheel heave rate / damping / inertance of a third element)
%        .tmd     struct m_kg, f_Hz, zeta ([F R]): a tuned mass on each UNSPRUNG mass (Den Hartog absorber)
%        .dmu_kg  [F R] change of the unsprung mass per corner;  .dms_kg change of the sprung mass
%        .csScale [F R] factor on the damper force curve;  .csFixed_Nspm [F R] skips the statistical linearisation
%        .nF      frequency points (default 1500)
% EQUATIONS (s = j omega; w_i = z - xs_i theta - y_i rf_i phi the body corner, trv_i = zu_i - w_i the compression)
%   corner dynamic stiffness D_i(s):  S1  ks + cs s          S3  ks + cs s + b s^2
%                                     S4  ks + cs s . b s^2 / (cs s + b s^2)
%                                     S5  ks + cs s (b s^2 + k1) / (cs s + b s^2 + k1)      (inerter force F = b (a1 - a2),
%                                         Smith 2002 "Synthesis of mechanical networks: the inerter", IEEE TAC 47(10))
%   Ksus(s) = diag(D) + bar [a -a; -a a], a = Karb / t^2  + heave [h h; h h]/2, h = kh + ch s + bh s^2
%   body    (Mb s^2 + E' Ksus G) qb - E' Ksus zu = 0          Mb = diag(ms, Ixx, Iyy), E = [1, -y, -xs], G = [1, -y rf, -xs]
%   wheels  (Mu(s) s^2 + Ksus + T) zu - Ksus G qb = T zr      T = diag(kt + ct s); Mu(s) = mu + md (cd s + kd)/(md s^2 + cd s + kd)
%   road    zr = P [zL; zR], P = [1 0; 0 1; e 0; 0 e], e = exp(-s L / V); S_zz = Phi(omega) [1 g; g 1], Phi(omega) = Phi(Omega)/V
%   output  sigma_F,i^2 = int |row_i(T (P - Hzu))|^2_C Phi d omega ; ratio_i = sigma_F,i / Fz_i (Heissing eq 2.202)
%   damper  the TTX force curve is not linear: cs is the STATISTICAL linearisation cs = E[Fd(v) v] / E[v^2] for a
%           Gaussian damper velocity of the RMS the solution itself gives (fixed point; Roberts & Spanos, Random
%           Vibration and Statistical Linearization, ch. 5). nv.csFixed_Nspm replaces it (e.g. the suite's +-0.05 m/s secant).
% OUTPUT R: .ratio (1x4 FL FR RL RR), .rmsF_N, .Fz_N (static + aero at V), .gripFactor (roadGripFactor.m per corner),
%   .gripMean (load-weighted), .cs_Nspm (the linearised damping), .rmsDamperVel_mps, .rmsRide_mm [front rear] (body
%   to road at the axle centre line), .rmsPitch_deg, .rmsRoll_deg, .modes (table: f_Hz, zeta, kind; S1 / S3 only)
if nargin < 4 || isempty(nv), nv = struct(); end
lay = upper(char(getfield_or(nv, 'layout', 'S1')));
b = ax2c(getfield_or(nv, 'b_kg', [0 0])); k1 = ax2c(getfield_or(nv, 'k1_Npm', [0 0]));
hv = getfield_or(nv, 'heave', struct());
hk = getfield_or(hv, 'k_Npm', [0 0]); hc = getfield_or(hv, 'c_Nspm', [0 0]); hb = getfield_or(hv, 'b_kg', [0 0]);
td = getfield_or(nv, 'tmd', struct()); tm = ax2c(getfield_or(td, 'm_kg', [0 0])); tfz = ax2c(getfield_or(td, 'f_Hz', [15 15])); tz = ax2c(getfield_or(td, 'zeta', [0.2 0.2]));
mu = M.mu + ax2c(getfield_or(nv, 'dmu_kg', [0 0])); ms = M.ms + getfield_or(nv, 'dms_kg', 0);
csScale = ax2c(getfield_or(nv, 'csScale', [1 1])); nF = getfield_or(nv, 'nF', 1500);
i0 = round(-M.trvGrid0 / M.trvGridD) + 1; ks = M.kwTab(i0, :);
kt = M.kt; ct = M.ct; y = M.y; xs = M.xs; rf = [M.rollFactorF M.rollFactorF M.rollFactorR M.rollFactorR];
q = 0.5 * M.rho * V^2; Fdn = q * M.CLA; FdF = Fdn * M.CoP; FdR = Fdn - FdF;
Fz = M.Wu + M.Ws + [FdF FdF FdR FdR] / 2;
if abs(getfield_or(nv, 'dms_kg', 0)) > 0 || any(mu ~= M.mu), Fz = Fz + (ms - M.ms) * M.g * [M.bs M.bs M.as M.as] / (2 * M.L) + (mu - M.mu) * M.g; end
E = [1 1 1 1; -y; -xs].'; G = [1 1 1 1; -y .* rf; -xs].'; Mb = diag([ms M.Ixx M.Iyy]);
aF = M.KarbF / M.tF^2; aR = M.KarbR / M.tR^2;
Karb = blkdiag([aF -aF; -aF aF], [aR -aR; -aR aR]);
Phi0 = getfield_or(road, 'Phi0_m3', 1e-6); Om0 = getfield_or(road, 'Omega0', 1); w = getfield_or(road, 'w', 2);
band = getfield_or(road, 'band_cpm', [0.011 2.83]); coh = getfield_or(road, 'coherence', 'isotropic'); rho = getfield_or(road, 'rho', 0.22);
Om = logspace(log10(2 * pi * band(1)), log10(2 * pi * band(2)), nF); om = V * Om;
gC = roadCoherence(Om, 0.5 * (M.tF + M.tR), coh, w, rho); Phw = Phi0 * (Om / Om0).^(-w) / V;
vw = M.vwGrid0:M.vwGridD:-M.vwGrid0; iv = round(-M.vwGrid0 / M.vwGridD) + 1;
cs = csScale .* (M.FdTab(iv + 5, :) - M.FdTab(iv - 5, :)) / (10 * M.vwGridD);      % start: the suite's +-0.05 m/s secant
fixed = isfield(nv, 'csFixed_Nspm') && ~isempty(nv.csFixed_Nspm);
if fixed, cs = ax2c(nv.csFixed_Nspm); end
[xg, wg] = gaussHermite(20);
for it = 1:25
    [vF, vV, vRide, vPitch, vRoll] = solveAll(cs);
    sv = sqrt(vV);
    if fixed, break, end
    csN = cs;
    for i = 1:4
        vk = sqrt(2) * max(sv(i), 1e-6) * xg; Fk = csScale(i) * interp1(vw, M.FdTab(:, i).', vk, 'linear', 'extrap');
        csN(i) = sum(wg .* Fk .* vk) / sqrt(pi) / max(sv(i), 1e-6)^2;
    end
    if max(abs(csN - cs) ./ cs) < 1e-4, cs = csN; break, end
    cs = 0.5 * cs + 0.5 * csN;
end
R.V = V; R.layout = lay; R.rmsF_N = sqrt(vF); R.Fz_N = Fz; R.ratio = R.rmsF_N ./ Fz;
R.gripFactor = roadGripFactor(M.tp, Fz, R.ratio); R.gripMean = sum(R.gripFactor .* Fz) / sum(Fz);
R.gripFront = sum(R.gripFactor(1:2) .* Fz(1:2)) / sum(Fz(1:2)); R.gripRear = sum(R.gripFactor(3:4) .* Fz(3:4)) / sum(Fz(3:4));
R.cs_Nspm = cs; R.rmsDamperVel_mps = sv; R.iterations = it;
R.rmsRide_mm = 1000 * sqrt(vRide); R.rmsPitch_deg = rad2deg(sqrt(vPitch)); R.rmsRoll_deg = rad2deg(sqrt(vRoll));
R.ks_Npm = ks; R.mu_kg = mu; R.ms_kg = ms;
% ---- modes (real matrices exist for S1 / S3 only) ----
R.modes = [];
if any(strcmp(lay, {'S1', 'S3'}))
    Kh = blkdiag(hk(1) * ones(2) / 2, hk(2) * ones(2) / 2); Ch = blkdiag(hc(1) * ones(2) / 2, hc(2) * ones(2) / 2); Bh = blkdiag(hb(1) * ones(2) / 2, hb(2) * ones(2) / 2);
    Ks = diag(ks) + Karb + Kh; Cs = diag(cs) + Ch; Bs = Bh; if strcmp(lay, 'S3'), Bs = Bs + diag(b); end
    K7 = [E.' * Ks * G, -E.' * Ks; -Ks * G, Ks + diag(kt)]; C7 = [E.' * Cs * G, -E.' * Cs; -Cs * G, Cs + diag(ct)];
    M7 = blkdiag(Mb, diag(mu)) + [E.' * Bs * G, -E.' * Bs; -Bs * G, Bs];
    [Vv, Dd] = eig([zeros(7) eye(7); -M7 \ K7, -M7 \ C7]); lam = diag(Dd);
    nm = {'heave', 'roll', 'pitch', 'hop FL', 'hop FR', 'hop RL', 'hop RR'}; sc = [1, 0.5 * M.tF, 0.5 * M.L, 1 1 1 1];
    keep = imag(lam) >= 0; lam = lam(keep); Vv = Vv(1:7, keep);
    f = abs(lam) / (2 * pi); z = -real(lam) ./ max(abs(lam), eps); kind = cell(numel(lam), 1);
    for j = 1:numel(lam), [~, id] = max(abs(Vv(:, j)).' .* sc); kind{j} = nm{id}; end
    [f, o] = sort(f); R.modes = table(f, z(o), kind(o), 'VariableNames', {'f_Hz', 'zeta', 'kind'});
end

    function [vF, vV, vRide, vPitch, vRoll] = solveAll(c)
        iF = zeros(4, nF); iV = zeros(4, nF); iR = zeros(2, nF); iP = zeros(1, nF); iRo = zeros(1, nF);
        for n = 1:nF
            s = 1i * om(n); C2 = [1 gC(n); gC(n) 1];
            switch lay
                case 'S1', Zb = c * s; Tv = s * ones(1, 4);
                case 'S3', Zb = c * s + b * s^2; Tv = s * ones(1, 4);
                case 'S4', Zi = b * s^2; Zb = (c * s) .* Zi ./ (c * s + Zi); Tv = Zb ./ c;
                case 'S5', Zi = b * s^2 + k1; Zb = (c * s) .* Zi ./ (c * s + Zi); Tv = Zb ./ c;
                otherwise, error('nvFullCarLinear:layout', 'Unknown layout %s (S1 | S3 | S4 | S5).', lay);
            end
            nz = b == 0 & any(strcmp(lay, {'S4', 'S5'})); Zb(nz) = c(nz) * s; Tv(nz) = s;   % an axle without an inerter keeps its plain damper
            h = hk + hc * s + hb * s^2;
            Ksus = diag(ks + Zb) + Karb + blkdiag(h(1) * ones(2) / 2, h(2) * ones(2) / 2);
            T = diag(kt + ct * s);
            kd = tm .* (2 * pi * tfz).^2; cdm = 2 * tz .* tm .* (2 * pi * tfz);
            mEff = mu; on = tm > 0; mEff(on) = mu(on) + tm(on) .* (cdm(on) * s + kd(on)) ./ (tm(on) * s^2 + cdm(on) * s + kd(on));
            A = [Mb * s^2 + E.' * Ksus * G, -E.' * Ksus; -Ksus * G, diag(mEff) * s^2 + Ksus + T];
            e = exp(-s * M.L / V); P = [1 0; 0 1; e 0; 0 e];
            X = A \ ([zeros(3, 2); T * P]);
            Xb = X(1:3, :); Xu = X(4:7, :);
            Hf = T * (P - Xu); Ht = Xu - G * Xb; Hv = (Tv.' * [1 1]) .* Ht; Hh = G * Xb - P;
            iF(:, n) = real(sum((Hf * C2) .* conj(Hf), 2)); iV(:, n) = real(sum((Hv * C2) .* conj(Hv), 2));
            Hr = [0.5 * (Hh(1, :) + Hh(2, :)); 0.5 * (Hh(3, :) + Hh(4, :))];
            iR(:, n) = real(sum((Hr * C2) .* conj(Hr), 2));
            iP(n) = real(Xb(3, :) * C2 * Xb(3, :)'); iRo(n) = real(Xb(2, :) * C2 * Xb(2, :)');
        end
        vF = trapz(om, iF .* Phw, 2).'; vV = trapz(om, iV .* Phw, 2).'; vRide = trapz(om, iR .* Phw, 2).';
        vPitch = trapz(om, iP .* Phw); vRoll = trapz(om, iRo .* Phw);
    end
end

function c = ax2c(a)
% [front rear] -> [FL FR RL RR]
a = a(:).'; if isscalar(a), a = [a a]; end
if numel(a) == 2, c = [a(1) a(1) a(2) a(2)]; else, c = a; end
end

function [x, w] = gaussHermite(n)
% Golub-Welsch nodes / weights of int exp(-x^2) f(x) dx (as vd/road/roadGripFactor.m)
i = 1:n-1; J = diag(sqrt(i / 2), 1) + diag(sqrt(i / 2), -1);
[Vv, Dd] = eig(J); [x, o] = sort(diag(Dd)); w = sqrt(pi) * Vv(1, o).^2; x = x(:)'; w = w(:)';
end
