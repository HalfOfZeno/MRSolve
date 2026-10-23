function map = aeroMapExample(ap, opts)
%AEROMAPEXAMPLE A typical FSAE undertray + wings ride-height map built from
% the car's scalar coefficients (14 Oct 2026) - to exercise the ride-height
% machinery and as a template for real data; NOT a measurement:
%   ClA rises as the front ride height drops (ground effect, ~0.4 % per mm
%   by default) and slightly as the rear drops, with a stall below
%   opts.stallFront_mm where it falls away; CdA follows ClA weakly; the
%   centre of pressure moves forward as the front drops (~0.2 % per mm).
%
%   map = aeroMapExample(ap)
%   map = aeroMapExample(ap, opts)   opts.kF (default 0.004 /mm), .kR (0.002),
%       .kCoP (0.002 /mm), .kDrag (0.0015 /mm), .stallFront_mm (15),
%       .hF_mm / .hR_mm grids (default 5:5:80 / 10:5:90)
%   car.aero.map = aeroMapExample(car.aero);   % switches it on
if nargin < 2, opts = struct(); end
kF = getfield_or(opts, 'kF', 0.004); kR = getfield_or(opts, 'kR', 0.002); kC = getfield_or(opts, 'kCoP', 0.002); kD = getfield_or(opts, 'kDrag', 0.0015);
stall = getfield_or(opts, 'stallFront_mm', 15);
hF = getfield_or(opts, 'hF_mm', 5:5:80); hR = getfield_or(opts, 'hR_mm', 10:5:90);
hF0 = getfield_or(ap, 'rideHeightFront_mm', 35); hR0 = getfield_or(ap, 'rideHeightRear_mm', 45);
[HR, HF] = meshgrid(hR, hF);
gain = 1 + kF * (hF0 - HF) + kR * (hR0 - HR);
gain = gain .* (1 - 0.6 * max(0, (stall - HF) / stall).^2);            % stall below the front limit
map = struct('enabled', true, 'hF_mm', hF, 'hR_mm', hR, 'ClA', ap.CL * ap.A * gain, ...
    'CdA', ap.CD * ap.A * (1 + kD * (hF0 - HF)), 'CoP', min(max(ap.CoP_front_frac + kC * (hF0 - HF), 0.2), 0.8), ...
    'source', 'aeroMapExample: PLACEHOLDER shape, not data');
end
