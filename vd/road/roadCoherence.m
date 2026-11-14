function g = roadCoherence(Omega, track, model, w, rho)
%ROADCOHERENCE Left/right wheel-track coherence of a random road (8 Nov 2026).
%
% CONTRACT
%   g = roadCoherence(Omega, track)                         isotropic, waviness w = 2
%   g = roadCoherence(Omega, track, model, w, rho)
%   Omega : spatial angular frequency [rad/m], any size, >= 0;  track : distance between the wheel tracks [m] > 0
%   model : 'isotropic' (default) | 'exp' | 'independent' | 'identical'
%   w     : PSD waviness exponent (Heissing eq 2.144), default 2;  rho : 'exp' decay constant [-], default 0.22
%   g     : coherence in [0, 1] used as the per-frequency correlation of the two tracks (same size as Omega)
% MODELS
%   isotropic : a road surface whose 2-D roughness is direction-independent with a 1-D track PSD ~ Omega^-w has the
%               track-to-track coherence g = 2^(1-nu)/Gamma(nu) z^nu K_nu(z), nu = w/2, z = Omega*track (for w = 2:
%               g = z K_1(z)). Derived here from the 2-D spectrum ~ k^-(w+1) (DESIGN.md sec 4.2); ISO 8608 recommends
%               the isotropic assumption, though measured roads are often LESS coherent at long wavelengths than it
%               predicts (Lamb & Rouillard / Bogsjo, summarised in the 2021 VU dual-track synthesis paper) - sweep it.
%   exp       : g = exp(-rho Omega track), a single-parameter exponential (Bogsjo-type form); rho = 0.22 puts g = 0.5
%               at a wavelength of twice the track - an ASSUMPTION, no measured constant in the provided texts
%   independent / identical : g = 0 / 1 (bounding cases)
if nargin < 3 || isempty(model), model = 'isotropic'; end
if nargin < 4 || isempty(w), w = 2; end
if nargin < 5 || isempty(rho), rho = 0.22; end
if ~(isscalar(track) && track > 0), error('roadCoherence:track', 'track must be a positive scalar [m].'); end
if any(Omega(:) < 0), error('roadCoherence:omega', 'Omega must be >= 0.'); end
switch lower(model)
    case 'isotropic'
        nu = w / 2;
        z = Omega * track;
        g = ones(size(z));
        pos = z > 1e-9;
        g(pos) = 2^(1 - nu) / gamma(nu) * z(pos).^nu .* besselk(nu, z(pos));
        g(~isfinite(g) | g < 0) = 0;
        g = min(g, 1);
    case 'exp'
        g = exp(-rho * Omega * track);
    case 'independent'
        g = zeros(size(Omega));
    case 'identical'
        g = ones(size(Omega));
    otherwise
        error('roadCoherence:model', 'Unknown coherence model ''%s'' (isotropic | exp | independent | identical).', model);
end
end
