function rp = roadProfilePSD(opts)
%ROADPROFILEPSD Two-track random road profile from the ISO 8608 / Heissing
% power spectral density, with left/right coherence and kerb events, as the
% table the 36-state transient model reads (car.transient.roadPSD) (8 Nov 2026).
%
% CONTRACT
%   rp = roadProfilePSD(opts)
%   opts.track_m      distance between the left and right wheel tracks [m] (REQUIRED - the car's track)
%   opts.Phi0_m3      PSD at the reference frequency, Phi_h(Omega0) [m^3 = m^2/(rad/m)], default 1e-6 (= 1 cm^3, see below)
%   opts.Omega0       reference spatial angular frequency [rad/m], default 1 (Heissing sec 2.4.3.5: 10^-2 cm^-1, L0 = 6.28 m)
%   opts.w            waviness, default 2 (Heissing: 1.7-3.3, standard 2; Genta 1997 sec 6.13.2: ISO n = 2)
%   opts.band_cpm     spatial-frequency band [cycles/m], default [0.011 2.83] (the ISO 8608 classification band;
%                     wavelengths 0.35-91 m; shorter waves are enveloped by the ~0.07-0.1 m contact patch)
%   opts.N, opts.dx_m grid points (default 8192) and spacing [m] (default 0.05): length N dx = 409.6 m, periodic
%   opts.coherence    'isotropic' (default) | 'exp' | 'independent' | 'identical' (roadCoherence.m), opts.rho
%   opts.seed         random seed (default 1)
%   opts.kerbs        struct array (optional): .s_m (start along the road), .side 'L' | 'R' | 'both', .height_m
%                     (default 0.025), .length_m (cosine base, default 1.0) - the kerbStrikeLoads.m basis
%   opts.X0, opts.Y0, opts.psi   where the road starts on the ground and its heading (default 0, 0, 0)
%   rp : zL, zR (1 x N+1 elevation [m], periodic: z(N+1) = z(1)), dzL, dzR (slopes dz/dxi [-]), dx, length, track,
%        X0, Y0, psi, rmsTarget (sqrt of the band-limited PSD integral [m]), rmsL, rmsR (of the synthesised random
%        part [m]), Omega, coherence (1 x n), opts
% THEORY (DESIGN.md sec 4)
%   PSD       Phi_h(Omega) = Phi_h(Omega0) (Omega/Omega0)^-w              Heissing & Ersoy 2011 eq 2.144
%   variance  sigma^2 = int Phi_h(Omega) dOmega over the band             Heissing eq 2.137-2.140
%   synthesis z(xi) = sum_k A_k cos(Omega_k xi + phi_k), A_k = sqrt(2 Phi_h(Omega_k) dOmega), uniform random phases
%             (harmonic superposition; one FFT). Right track: the same amplitudes (so BOTH tracks carry the target PSD
%             exactly, not just in expectation) with the phase offset +-acos(g(Omega)) from the left track, random sign:
%             the co-spectrum over the auto-spectrum is g exactly per frequency and the quadrature part averages out
%             (the correlated + uncorrelated split of the dual-track literature gives the same g only on average).
%   wheelbase the rear wheels read the same tracks a wheelbase later: the transient model looks the profile up at each
%             wheel's ground position, so the delay L/V (Genta 1997 sec 6.9, "wheelbase filtering", tau = l/V) is automatic.
% CLASS CHOICE (ASSUMPTION - replace with logged data): Phi0 = 1e-6 m^3 = 1 cm^3, which is (a) the German AUN target
%   for NEW roads (Heissing sec 2.4.3.5: target 1 cm^3, warning 3, reconstruction 9) and (b) the geometric mean of
%   ISO 8608 class A (Gd(n0 = 0.1 c/m) = 16e-6 m^3 -> Phi(1 rad/m) = Gd(n0) 2 pi n0^2 = 1.0e-6 m^3). FS events run on
%   race-circuit or airfield asphalt laid to at least new-road standard. Sweep 0.25e-6..4e-6; measure it (laser ride
%   height or damper potentiometers + wheel accelerometers -> an inverse quarter-car estimate) before trusting it.
if nargin < 1 || ~isstruct(opts) || ~isfield(opts, 'track_m')
    error('roadProfilePSD:track', 'opts.track_m (the car''s track, m) is required.');
end
known = {'track_m', 'Phi0_m3', 'Omega0', 'w', 'band_cpm', 'N', 'dx_m', 'coherence', 'rho', 'seed', 'kerbs', 'X0', 'Y0', 'psi'};
fn = fieldnames(opts);
for k = 1:numel(fn)
    if ~any(strcmp(fn{k}, known)), error('roadProfilePSD:unknownField', 'Unknown option "%s" (known: %s).', fn{k}, strjoin(known, ', ')); end
end
B = opts.track_m;
Phi0 = getfield_or(opts, 'Phi0_m3', 1e-6); Om0 = getfield_or(opts, 'Omega0', 1); w = getfield_or(opts, 'w', 2);
band = getfield_or(opts, 'band_cpm', [0.011 2.83]);
N = getfield_or(opts, 'N', 8192); dx = getfield_or(opts, 'dx_m', 0.05);
coh = getfield_or(opts, 'coherence', 'isotropic'); rho = getfield_or(opts, 'rho', 0.22);
seed = getfield_or(opts, 'seed', 1);
if ~(B > 0 && Phi0 >= 0 && Om0 > 0 && w > 0), error('roadProfilePSD:params', 'Need track > 0, Phi0 >= 0, Omega0 > 0, w > 0.'); end
if ~(N >= 16 && mod(N, 2) == 0), error('roadProfilePSD:N', 'N must be an even integer >= 16.'); end
if ~(dx > 0 && numel(band) == 2 && band(1) > 0 && band(2) > band(1)), error('roadProfilePSD:band', 'Need dx > 0 and 0 < band(1) < band(2).'); end
if 2 * pi * band(2) > pi / dx, error('roadProfilePSD:nyquist', 'band(2) = %g c/m exceeds the grid Nyquist %g c/m: reduce dx.', band(2), 0.5 / dx); end
Lr = N * dx; dOm = 2 * pi / Lr;
k = 1:(N/2 - 1); Om = k * dOm;
inBand = Om >= 2 * pi * band(1) & Om <= 2 * pi * band(2);
Phi = Phi0 * (Om / Om0).^(-w);
A = zeros(size(Om)); A(inBand) = sqrt(2 * Phi(inBand) * dOm);
g = roadCoherence(Om, B, coh, w, rho);
sOld = rng; rng(seed, 'twister');                         % local, reproducible; the caller's stream is restored
pL = 2 * pi * rand(size(Om)); sgn = sign(rand(size(Om)) - 0.5); sgn(sgn == 0) = 1;
rng(sOld);
ZL = A .* exp(1i * pL);
ZR = A .* exp(1i * (pL + sgn .* acos(min(max(g, 0), 1))));   % same amplitude, phase offset acos(g): co-spectrum / auto = g exactly
zL = synth(ZL, N); zR = synth(ZR, N);
rp.rmsTarget = sqrt(sum(Phi(inBand) * dOm));
rp.rmsL = sqrt(mean(zL.^2)); rp.rmsR = sqrt(mean(zR.^2));
% ---- kerbs: cosine bumps on one or both tracks ----
xi = (0:N-1) * dx;
kb = getfield_or(opts, 'kerbs', []);
for j = 1:numel(kb)
    s0 = kb(j).s_m; h = getfield_or(kb(j), 'height_m', 0.025); Lk = getfield_or(kb(j), 'length_m', 1.0); side = upper(getfield_or(kb(j), 'side', 'L'));
    if ~(Lk > 0 && s0 >= 0 && s0 + Lk <= Lr), error('roadProfilePSD:kerb', 'Kerb %d must lie inside the road (0..%g m) with length > 0.', j, Lr); end
    on = xi >= s0 & xi <= s0 + Lk;
    bump = zeros(size(xi)); bump(on) = 0.5 * h * (1 - cos(2 * pi * (xi(on) - s0) / Lk));
    switch side
        case 'L', zL = zL + bump;
        case 'R', zR = zR + bump;
        case 'BOTH', zL = zL + bump; zR = zR + bump;
        otherwise, error('roadProfilePSD:side', 'Kerb side must be L, R or both.');
    end
end
% ---- tables for the transient model (periodic closure, central-difference slopes) ----
dL = (circshift(zL, -1) - circshift(zL, 1)) / (2 * dx);
dR = (circshift(zR, -1) - circshift(zR, 1)) / (2 * dx);
rp.zL = [zL zL(1)]; rp.zR = [zR zR(1)]; rp.dzL = [dL dL(1)]; rp.dzR = [dR dR(1)];
rp.dx = dx; rp.length = Lr; rp.track = B;
rp.X0 = getfield_or(opts, 'X0', 0); rp.Y0 = getfield_or(opts, 'Y0', 0); rp.psi = getfield_or(opts, 'psi', 0);
rp.Omega = Om; rp.coherence = g; rp.opts = opts;
rp.Phi0_m3 = Phi0; rp.Omega0 = Om0; rp.w = w; rp.band_cpm = band;
end

function z = synth(Z, N)
% z(n) = sum_k A_k cos(2 pi k n / N + phi_k) through one inverse FFT (Hermitian spectrum)
Y = zeros(1, N);
Y(2:N/2) = N / 2 * Z;
Y(N/2 + 2:N) = conj(fliplr(Y(2:N/2)));
z = real(ifft(Y));
end
