function box = aeroRuleBox(car, opts)
%AERORULEBOX The achievable aero design box WITHOUT running designAero
% (24 Oct 2026, whole-car optimizer): the same T.7 rule-box arithmetic as
% aero/designAero.m section 4 - a front wing of full chord ahead of the
% tyres (T.7.5.a / T.7.6.1), a rear wing in the Rear Aero Zone (T.7.5.b /
% T.7.6.3) and a floor, at the CL3D a multi-element endplated wing reaches
% (Katz ch. 6: front ~2.8 in ground effect, rear ~2.4, floor 0.8 per m^2) -
% plus the registry bounds of the other aero variables.
%
%   box = aeroRuleBox(car)            box = aeroRuleBox(car, opts)
%     opts.aeroBox      a struct with any of the fields below to override
%     opts.LD           L/D of the ADDED downforce (default 3.5, Katz: a typical
%                       FSAE wing + undertray package; designAero's middle case)
%     opts.CdA_body     body drag area paid regardless (default 0.55 m^2)
%     opts.CL3D_front / CL3D_rear / CL3D_floor, frontChordMax_m (0.55),
%     rearChordMax_m (0.70), floorArea_m2 (0.9)   as designAero
%   box.ClA_min / ClA_max     lift area, m^2 (max = front + rear + floor)
%   box.front / rear / floor  the three contributions to ClA_max
%   box.CoP                   [lo hi] front share (registry)
%   box.angle_deg             [lo hi] rear wing angle (registry)
%   box.hF_mm / hR_mm         [lo hi] static ride heights (registry)
%   box.LD, box.CdA_body      the drag rule CdA = CdA_body + ClA / LD
%   box.rulesBox              the T.7 dimensions used
if nargin < 2 || isempty(opts), opts = struct(); end
g = car.geometry; tw = g.tireSectionWidth_m;
rb.frontWidth_m = g.trackFront_m + tw;            % T.7.6.1 outer faces of the front tyres
rb.rearWidth_m  = g.trackRear_m - tw;             % T.7.3.3 / T.7.6.3 inner faces of the rear tyres
rb.frontMaxAhead_m = 0.700;                       % T.7.5.a
rb.rearMaxBehind_m = 0.250;                       % T.7.5.b
rb.rearMaxHeight_m = 1.200;                       % T.7.7.1.a
CL3D_front = getfield_or(opts, 'CL3D_front', 2.8);
CL3D_rear  = getfield_or(opts, 'CL3D_rear', 2.4);
CL3D_floor = getfield_or(opts, 'CL3D_floor', 0.8);
box.front = CL3D_front * rb.frontWidth_m * min(rb.frontMaxAhead_m, getfield_or(opts, 'frontChordMax_m', 0.55));
box.rear  = CL3D_rear  * rb.rearWidth_m  * getfield_or(opts, 'rearChordMax_m', 0.70);
box.floor = CL3D_floor * getfield_or(opts, 'floorArea_m2', 0.9);
box.ClA_min = 0;
box.ClA_max = box.front + box.rear + box.floor;
box.LD = getfield_or(opts, 'LD', 3.5);
box.CdA_body = getfield_or(opts, 'CdA_body', 0.55);
R = carRegistry();
box.CoP = regBounds(R, 'aero.CoP_front_frac', [0.2 0.7]);
box.angle_deg = regBounds(R, 'aero.rearWing.angle_deg', [0 16]);
box.hF_mm = regBounds(R, 'aero.rideHeightFront_mm', [10 80]);
box.hR_mm = regBounds(R, 'aero.rideHeightRear_mm', [10 100]);
claReg = regBounds(R, 'aero.CL', [0 5]);
box.ClA_max = min(box.ClA_max, claReg(2) * getfield_or(car.aero, 'A', 1));
box.rulesBox = rb;
% caller overrides (opts.aeroBox = struct('ClA_max', 4.0, ...))
ob = getfield_or(opts, 'aeroBox', struct());
if isstruct(ob)
    fn = fieldnames(ob);
    for k = 1:numel(fn), box.(fn{k}) = ob.(fn{k}); end
end
end

function b = regBounds(R, path, default)
j = find(R.path == string(path), 1);
if isempty(j), b = default; else, b = [R.lo(j), R.hi(j)]; end
end
