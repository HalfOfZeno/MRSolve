function fl = aeroFloorDefaults(g)
%AEROFLOORDEFAULTS Undertray + diffuser definition for aeroFloor (21 Nov 2026, body / cooling / undertray study).
%
%   fl = aeroFloorDefaults(g)     g: struct of design variables (all optional, MR003 values as defaults):
%     .x_le      floor leading edge X, m (default -0.2615: the front-tyre leading edge, T 2.1.4 keep-out ahead of it)
%     .x_d       side-tunnel diffuser start X, m (default 1.29, undertray r2)
%     .th1_deg   tunnel ramp angle from x_d to the kink x_k (default 8.0, r2 outer zone)
%     .x_k       kink X, m (default 1.69: behind the rear lower-wishbone rear pickup PB, X 1689)
%     .th2_deg   tunnel angle from the kink to the end (default 18.0, r2)
%     .x_e       diffuser end X, m (default 2.0615: T 8.2.3, 250 mm behind the rear tyre, radius 261.5)
%     .b_m       floor / tunnel outer half-width, m (default 0.4755: rear tyre inboard plane 485.5 - 10 mm)
%     .bc_m      centre-zone half-width, m (default 0.20: engine sump / diff mount DLa at |Y| 64, Z 68.7)
%     .nTunnels  diffuser channels per side, split by strakes / fences (default 1)
%     .outerExtra_m  unfenced side floor beyond b between the wheels (default 0)
%     .centreRise_m  centre-zone roof rise at the end (default 0.071, r2 centre: Z 119.3 at X 2061.5)
%     .WB_m      wheelbase (default 1.55)
%     .inletL_m, .inletKick_m  raised floor leading edge: the first 0.15 m rise 25 mm to the front (parabolic), so the
%                throat is not the leading edge in dive (common FS practice: radiused / kicked-up floor front)
% CONSTANTS and sources (labelled):
%   eta0 0.715   diffuser recovery efficiency: least-squares fit of the 1-D model to the measured diffuser-inlet
%                suction of the Senior & Zhang 17 deg body (Cp -2.15 / -2.33 / -2.60 at 60 / 50 / 34 mm; rms 0.07, the
%                measurement uncertainty is +-0.066) with zetaIn 0.05 and Cf 0.003 for that clean-nosed body
%   Cpb -0.19    diffuser exit / base pressure (Senior: base centre-line Cp -0.188 at h/d 0.217). ASSUMED to hold for
%                the car (the rear wing's upwash would lower it: not modelled, conservative)
%   zetaIn 0.20  inlet loss of the floor leading edge in the front-wheel / front-wing wake: ASSUMPTION (4 x the clean-
%                nose value; Katz, Race Car Aerodynamics: the underbody inlet sees the front-wheel wake)
%   Cf 0.003     turbulent skin friction, Re_x ~ 1e6 (White, Viscous Fluid Flow): one wall (the ground moves)
%   kmin 0.5, kslope 1.0  force reduction below 0.7 d theta (Ruhrmann & Zhang 2003): shape ASSUMED (Senior regime C/D)
%   etaAt20 0.85 recovery at 20 deg relative to 17 deg: ASSUMPTION (hysteresis / separation above 15 deg, R&Z)
%   kSpan, dxcp  from aeroFloorShape (vortex lattice with ground image); defaults 0.78 / 0 until it is run
%   kOuter 0.5   unfenced outer floor suction relative to the channel: ASSUMPTION
if nargin < 1 || isempty(g), g = struct(); end
d = struct('x_le', -0.2615, 'x_d', 1.29, 'th1_deg', 8.0, 'x_k', 1.69, 'th2_deg', 18.0, 'x_e', 2.0615, 'b_m', 0.4755, ...
    'bc_m', 0.20, 'nTunnels', 1, 'outerExtra_m', 0, 'centreRise_m', 0.071, 'WB_m', 1.55, 'inletL_m', 0.15, 'inletKick_m', 0.025);
f = fieldnames(g); for k = 1:numel(f), d.(f{k}) = g.(f{k}); end
fl = struct();
fl.design = d; fl.WB_m = d.WB_m; fl.x_le = d.x_le; fl.nx = 240; fl.hMin_m = 0.002;
fl.inletL_m = d.inletL_m; fl.inletKick_m = d.inletKick_m;
fl.eta0 = 0.715; fl.Cpb = -0.19; fl.zetaIn = 0.20; fl.Cf = 0.003; fl.kmin = 0.5; fl.kslope = 1.0; fl.etaAt20 = 0.85; fl.kOuter = 0.5;
dzk = (d.x_k - d.x_d) * tand(d.th1_deg); dze = dzk + (d.x_e - d.x_k) * tand(d.th2_deg);
zc = struct('name', 'centre', 'x_e', d.x_e, 'halfWidth_m', d.bc_m, 'halfWidthChannel_m', d.bc_m, ...
    'roof_x', [1.745 d.x_e], 'roof_dz', [0 d.centreRise_m], 'kSpan', 0.78, 'dxcp', 0);
zt = struct('name', 'tunnels', 'x_e', d.x_e, 'halfWidth_m', d.b_m - d.bc_m, 'halfWidthChannel_m', (d.b_m - d.bc_m) / (2 * d.nTunnels), ...
    'roof_x', [d.x_d d.x_k d.x_e], 'roof_dz', [0 dzk dze], 'kSpan', 0.78, 'dxcp', 0);
fl.zones = [zc zt];
fl.outer = struct('halfWidthExtra_m', d.outerExtra_m, 'x0', 0.3465, 'x1', 1.2035);   % T 2.1.3 bands 336.5 / 1213.5 with 10 mm margin
fl.source = sprintf('aeroFloor: x_le %.3f, tunnels x_d %.3f th1 %.1f to x_k %.3f th2 %.1f to x_e %.4f, b %.4f, centre %.2f, n %d, outer %.3f', ...
    d.x_le, d.x_d, d.th1_deg, d.x_k, d.th2_deg, d.x_e, d.b_m, d.bc_m, d.nTunnels, d.outerExtra_m);
end
