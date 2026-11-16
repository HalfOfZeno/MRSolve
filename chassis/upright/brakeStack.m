function B = brakeStack(rims, opts)
%BRAKESTACK Where the brake rotor and caliper sit relative to the TYRE CENTRELINE so that every supported rim
% configuration fits - the rim-offset-agnostic upright (user, 16 Nov 2026: "Can we also do uprights? Is it possible to
% design it rim offsets agnostic?"). Axial a: along the wheel axis, OUTBOARD positive, origin at the tyre centreline
% (WCP); r: radius from the axis; mm.
%
%   B = brakeStack()                     Keizer 13" Slepen, every inner >= outer half pair of an 8" wheel (0.5" drop)
%   B = brakeStack(rims, opts)           rims: struct array of rimKeizerSlepen13 outputs (the supported set)
%   opts.rotor    struct OD, t, ID, bc, nBolts, hole, mass_kg (default Wilwood 160-1602: 10.00 x 0.25 in, 5 x 5.00 in,
%                 3/8 in bolts, ID 4.10 in, 3.20 lb - the 0.25 in disc the GP200 needs; user 16 Nov: "assume the 0.25in")
%   opts.caliper  struct E (outside radius), D1, A (lug bolt-circle radius), mountOffset (rotor centre plane -> lug face,
%                 inboard), width (axial body width), length (chord), lugSpacing, lugHole (default Wilwood GP200
%                 120-17702 / 120-16888, FL255 rev 08/16/2024, 10.00 in disc row: E 142.8, D1 99.1, A 103.4; mount
%                 offset 0.86 in = 21.8; 2.375 in lug spacing; body 97.8 x 51.2 from the GP200 STEP)
%   opts.clearance  static running clearance, mm (default 3); opts.tol  machined-stack tolerance (ISO 2768-m, default 1)
% B.rotorPlane_mm   rotor centre plane, the most outboard position every supported rim allows
% B.caliperBody_mm  [a_in a_out]; B.lugFace_mm; B.binding (which rim / feature sets it)
% B.rims            per rim: inner/outer half, ET (hub face), mating face, margins (caliper vs the flange fasteners and the
%                   flange-to-barrel cone; rotor vs the fasteners), the hub-flange spacer the hub drawing takes
% B.radialMargin_mm caliper outside radius vs the barrel ID (minus clearance)
% B.uprightAxialMax_mm  the most outboard axial position an upright point inside the rotor radius may take
%                   (rotor plane - half thickness - clearance - 15 mm ball-joint / clevis envelope): the corner solve's
%                   upright-in-wheel row (opt/ranked/evaluateCornerR, car.geometry.uprightAxialMin_mm = -this)
% Rule of the rim set (Keizer, any centre): the mating face sits at -3.62 - 12.7 (outer - inner half, in) mm from the
% tyre centreline, INDEPENDENT of the centre's drop (the drop only moves the hub face). So "inner half >= outer half"
% keeps the mating face at or outboard of -3.6 mm for every centre, and one brake / upright position serves them all.
if nargin < 1 || isempty(rims)
    rims = arrayfun(@(i) rimKeizerSlepen13(i, 8 - i, 'drop05'), 4:7);
end
if nargin < 2, opts = struct(); end
in = 25.4;
rot = getfield_or(opts, 'rotor', struct('name', 'Wilwood 160-1602', 'OD', 10.00 * in, 't', 0.25 * in, 'ID', 4.10 * in, ...
    'bc', 5.00 * in, 'nBolts', 5, 'hole', 0.391 * in, 'mass_kg', 3.20 * 0.4536));
cal = getfield_or(opts, 'caliper', struct('name', 'Wilwood GP200 (120-17702 / 120-16888)', 'E', 142.8, 'D1', 99.1, 'A', 103.4, ...
    'mountOffset', 0.86 * in, 'width', 51.2, 'length', 97.8, 'lugSpacing', 2.375 * in, 'lugHole', 0.32 * in));
c = getfield_or(opts, 'clearance', 3); tol = getfield_or(opts, 'tol', 1); bj = getfield_or(opts, 'jointEnvelope', 15);
n = numel(rims); lim = zeros(n, 3);
for k = 1:n
    W = rims(k);
    nutFace = W.mate_mm - 0.125 * in - W.flange.fastenerStandOut_mm;   % inboard face of the flange nuts / heads (r 123.75 +- 8)
    coneA = interp1(W.barrel(1:4, 2), W.barrel(1:4, 1), min(cal.E + c, W.barrel(4, 2)), 'linear', 'extrap');   % cone at r = E + c
    lim(k, :) = [nutFace - c - tol - cal.width / 2, coneA - c - tol - cal.width / 2, nutFace - c - tol - rot.t / 2];
end
[aRot, iw] = min(min(lim, [], 2)); [~, jf] = min(lim(iw, :));
feat = {'caliper vs the flange fasteners', 'caliper vs the flange-to-barrel cone', 'rotor vs the flange fasteners'};
B.rotor = rot; B.caliper = cal;
B.rotorPlane_mm = aRot;
B.caliperBody_mm = aRot + [-1 1] * cal.width / 2;
B.lugFace_mm = aRot - cal.mountOffset;
B.binding = sprintf('%s, inner %g / outer %g in', feat{jf}, rims(iw).innerBC_in, rims(iw).outerBC_in);
B.radialMargin_mm = min([rims.barrelMinR_mm]) - c - cal.E;
B.uprightAxialMax_mm = aRot - rot.t / 2 - c - bj;
B.rims = table([rims.innerBC_in]', [rims.outerBC_in]', arrayfun(@(w) string(w.centre.name), rims)', [rims.ET_mm]', [rims.mate_mm]', ...
    lim(:, 1) - aRot, lim(:, 2) - aRot, lim(:, 3) - aRot, [rims.ET_mm]' - min([rims.ET_mm]), ...
    'VariableNames', {'inner_in', 'outer_in', 'centre', 'ET_mm', 'mate_mm', 'marginCalFasteners', 'marginCalCone', 'marginRotor', 'hubSpacer_mm'});
end
