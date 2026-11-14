function Q = quarterCarRoadHolding(qc, road, V)
%QUARTERCARROADHOLDING Analytic RMS dynamic wheel load of a two-mass quarter
% car on a random road (8 Nov 2026). The fast check of the time-domain
% 36-state result, and a cheap road-holding metric for the optimiser.
%
% CONTRACT
%   Q = quarterCarRoadHolding(qc, road, V)
%   qc   : .ms (sprung mass on the corner) [kg], .mu (unsprung) [kg], .ks (wheel rate) [N/m], .cs (damping at the
%          wheel) [N s/m], .kt (tyre radial rate) [N/m], .ct (tyre damping) [N s/m]; optional .Fstat [N] (default
%          (ms + mu) g - pass the static + aero load when downforce matters)
%   road : roadProfilePSD output, or a struct with .Phi0_m3, .Omega0, .w, .band_cpm
%   V    : speed [m/s] (scalar or vector)
%   Q.ratio    RMS(Fz,dyn / Fz,stat) [-] (same size as V)   (Heissing & Ersoy 2011 sec 2.4.7.2 eq 2.202)
%   Q.rmsF_N   RMS dynamic tyre force [N];  Q.omega, Q.H (|F/z_r| on the last V), Q.Phi_omega
% THEORY: the two-mass model of Heissing sec 2.4.5.2 (Genta 1997 sec 6.8.2), in the frequency domain
%   [ms s^2 + cs s + ks, -(cs s + ks); -(cs s + ks), mu s^2 + (cs + ct) s + ks + kt] [zs; zu] = [0; (ct s + kt) zr]
%   F_dyn = (kt + ct s)(zr - zu);  Phi_h(omega) = Phi_h(Omega)/V, omega = V Omega   (Heissing eq 2.143, Genta eq 6.140)
%   sigma_F^2 = int |F_dyn / zr|^2 Phi_h(omega) d omega over the road band
% Linear (no wheel lift, no bump stops, linear damper): the 36-state model captures those.
req = {'ms', 'mu', 'ks', 'cs', 'kt', 'ct'};
for k = 1:numel(req)
    if ~isfield(qc, req{k}) || ~(isscalar(qc.(req{k})) && qc.(req{k}) >= 0), error('quarterCarRoadHolding:qc', 'qc.%s must be a scalar >= 0.', req{k}); end
end
if qc.ms <= 0 || qc.mu <= 0 || qc.kt <= 0, error('quarterCarRoadHolding:qc', 'ms, mu and kt must be > 0.'); end
Phi0 = getfield_or(road, 'Phi0_m3', 1e-6); Om0 = getfield_or(road, 'Omega0', 1); w = getfield_or(road, 'w', 2);
band = getfield_or(road, 'band_cpm', [0.011 2.83]);
Fst = getfield_or(qc, 'Fstat', (qc.ms + qc.mu) * 9.81);
Om = logspace(log10(2 * pi * band(1)), log10(2 * pi * band(2)), 4000);
ratio = zeros(size(V)); rmsF = zeros(size(V));
for i = 1:numel(V)
    om = V(i) * Om; s = 1i * om;
    a11 = qc.ms * s.^2 + qc.cs * s + qc.ks; a12 = -(qc.cs * s + qc.ks);
    a22 = qc.mu * s.^2 + (qc.cs + qc.ct) * s + qc.ks + qc.kt;
    zu = a11 .* (qc.ct * s + qc.kt) ./ (a11 .* a22 - a12.^2);
    H = (qc.kt + qc.ct * s) .* (1 - zu);
    Phw = Phi0 * (Om / Om0).^(-w) / V(i);
    rmsF(i) = sqrt(trapz(om, abs(H).^2 .* Phw));
    ratio(i) = rmsF(i) / Fst;
end
Q.ratio = ratio; Q.rmsF_N = rmsF; Q.omega = om; Q.H = abs(H); Q.Phi_omega = Phw; Q.Fstat_N = Fst;
end
