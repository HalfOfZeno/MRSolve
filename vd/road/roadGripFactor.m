function f = roadGripFactor(tp, Fz, ratio, camber_deg)
%ROADGRIPFACTOR Mean peak-grip factor of a tyre whose load fluctuates about Fz
% with a Gaussian RMS of ratio x Fz (8 Nov 2026): f = E[F_peak(Fz')] / F_peak(Fz).
% A QSS / GGV hook for the grip a rough road costs (Heissing & Ersoy 2011 sec 2.6.1: because F_peak(Fz) is
% DEGRESSIVE, a fluctuating load transfers less mean force than a steady one).
%
% CONTRACT
%   f = roadGripFactor(tp, Fz, ratio)            f = roadGripFactor(tp, Fz, ratio, camber_deg)
%   tp : tyre (tire_peak_forces.m input);  Fz : mean load [N] (any size);  ratio : RMS(Fz,dyn/Fz,stat) [-] (scalar
%   or same size, e.g. quarterCarRoadHolding(...).ratio);  camber_deg : as tire_peak_forces (default 0)
%   f  : lateral factor (<= 1 for a degressive tyre; same size as Fz). Loads that dip below zero carry no force
%        (wheel lift). 20-point Gauss-Hermite quadrature.
% CHECK: for MF 5.2 at zero camber F_peak = (pDy1 + pDy2 (Fz - Fz0)/Fz0) Fz is quadratic, so exactly (no lift)
%   f = 1 + pDy2 sigma^2 / (Fz0 F_peak(Fz)), sigma = ratio Fz.
% NOT INCLUDED: the time lag of the force build-up after a load change (Heissing sec 2.6.1 second effect, relaxation
%   length) - the 36-state transient model has it; this factor is the static (load-sensitivity) part only.
if nargin < 4 || isempty(camber_deg), camber_deg = 0; end
if any(ratio(:) < 0), error('roadGripFactor:ratio', 'ratio must be >= 0.'); end
[xg, wg] = gaussHermite(20);                     % int exp(-x^2) h(x) dx ~ sum w h(x)
F0 = tire_peak_forces(Fz, tp, camber_deg);
acc = zeros(size(Fz));
sig = ratio .* Fz;
for k = 1:numel(xg)
    Fk = Fz + sqrt(2) * sig * xg(k);
    Pk = tire_peak_forces(max(Fk, 0), tp, camber_deg);
    Pk(Fk <= 0) = 0;
    acc = acc + wg(k) / sqrt(pi) * Pk;
end
f = acc ./ max(F0, eps);
end

function [x, w] = gaussHermite(n)
% Golub-Welsch: nodes / weights of int exp(-x^2) f(x) dx
i = 1:n-1;
J = diag(sqrt(i / 2), 1) + diag(sqrt(i / 2), -1);
[Vv, Dd] = eig(J);
[x, o] = sort(diag(Dd));
w = sqrt(pi) * Vv(1, o).^2;
x = x(:)'; w = w(:)';
end
