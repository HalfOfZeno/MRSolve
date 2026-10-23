function tbl = wilwood_gp200_caliper()
%WILWOOD_GP200_CALIPER Real part-number/spec table for the Wilwood "GP200"
% billet aluminum brake caliper (part family FL255) -- "Widely used in
% college Formula SAE vehicles" per Wilwood's own datasheet.
%
% Source: Wilwood Engineering datasheet, PN 120-17702 / 120-16888
% ("GP200 CALIPER, 1.25, .25 ROTOR, 2.375 MT", Hard Ano finish), supplied
% by the team 2026-09-22. Transcribed verbatim -- this is real hardware
% data, not a placeholder.
%
%   tbl = wilwood_gp200_caliper()
%
%   tbl.part_no{1,2}     : the two mounting variants (above-axle NPT
%                          inlet vs. below-axle straight-thread inlet,
%                          otherwise identical)
%   tbl.bore_in / bore_m  : single-piston-bore diameter (this is a 1-piston-
%                          per-side, 2-piston-total "GP200" caliper, NOT a
%                          4-piston design -- one bore each side)
%   tbl.piston_area_m2    : pi/4*bore_m^2, ONE bore's clamp-relevant area
%   tbl.rotor_thickness_in: 0.25 in rotor thickness this caliper is set up for
%   tbl.mount_spacing_in  : 2.375 in lug/mount hole spacing (bolt pattern)
%   tbl.weight_lb          : < 1 lb per corner (billet aluminum body)
%   tbl.rotor_diam_table_in / _mm : the 6 disc-diameter options this
%                          caliper family is dimensioned for, with each
%                          row's outside radius "E", height "D1", and bolt
%                          circle radius "A" (all from the datasheet's
%                          mounting-dimension table; NaN where not given)
%   tbl.pad_compound      : {'Purple (150-12270K, aluminum rotor)'; ...
%                            'BP-28 racing (150-28-4908K)'} -- both pad
%                          type "4908", 1.61 x 1.78 x 0.31 in
%
% WHY THIS MATTERS HERE: everything this codebase currently assumes about
% braking (sim/build_ggv.m, sim/build_ggv_surface.m) treats the brake
% SYSTEM as non-limiting -- veh.brake_bias_front sets how a commanded
% brake force is SPLIT front/rear, and the achievable total is capped
% purely by TIRE grip (see build_ggv.m's braking-loop header, 2026-09-22
% fixed-bias-ratio rewrite). Nothing checks whether the physical caliper/
% pad/rotor/master-cylinder system can actually GENERATE enough clamp
% force to reach that tire-limited deceleration in the first place. This
% table is what a brake-TORQUE-CAPACITY check would need:
%   F_clamp_per_pad = P_line * piston_area_m2        (per bore, per side)
%   F_clamp_total   = F_clamp_per_pad * 2 (two pads, caliper straddles rotor)
%   F_friction      = F_clamp_total * mu_pad          (mu_pad ~0.4-0.55 for
%                                                       BP-28/Purple compounds)
%   T_brake         = F_friction * r_effective         (r_effective from the
%                                                       rotor_diam_table_in
%                                                       row for the fitted
%                                                       rotor size)
% compared against T_needed = Fx_tire_limited * r_wheel_loaded at each
% (V, ay) grid point -- i.e. "is this caliper/rotor/pad combo big enough,
% or is the brake system itself the binding constraint before the tires
% are?" That check is now built: sim/brake_torque_capacity.m (per-axle
% hardware caps, balance-bar or tandem master cylinders) feeds the braking
% limit in sim/solve_ax_limits.m, using the placeholder pedal/MC inputs in
% vehicle_params_default.m together with the real piston areas below.

tbl = struct();
tbl.part_no = { ...
    '120-17702 (above-axle mount, 1/8"-27 NPT inlet)'; ...
    '120-16888 (below-axle mount, 3/8"-24 straight inlet, inverted logo)' };

tbl.bore_in    = 1.25;
tbl.bore_m     = tbl.bore_in * 0.0254;
tbl.piston_area_m2 = pi/4 * tbl.bore_m^2; % single bore, per side

tbl.rotor_thickness_in = 0.25;
tbl.mount_spacing_in   = 2.375; % "2.375 MT" -- lug mounting hole spacing

tbl.weight_lb = 1.0; % "< 1 lb" per Wilwood's datasheet

% Disc-diameter-dependent mounting dims (Outside Radius "E", Height "D1",
% Bolt Circle Radius "A"). Wilwood publishes these per rotor size so the
% correct caliper bracket offset can be picked; NOT all three dimensions
% were legible/given for every row in the transcribed sheet -- fill in
% NaN rows once cross-checked against the actual bracket drawing.
tbl.rotor_diam_in  = [8.00; 8.75; 10.00; 10.50; 10.75; 11.00];
tbl.rotor_diam_mm  = tbl.rotor_diam_in * 25.4; % 203.2 - 279.4 mm
% Note: 8.00" (203.2 mm) is exactly FSAE rule V.4.1's wheel-diameter floor
% (wheels must be 203.2 mm / 8.0 in or more) -- coincidence of units, not
% a rule constraint on rotor size. What fits is set by the wheel barrel
% and caliper clearance: roughly 8-8.5" inside a 10" wheel, ~10-10.5"
% inside a 13" wheel -- check vehicle_params_default.m's
% brake_rotor_diam_in (10" placeholder) against the wheel actually fitted
% (its wheel_radius placeholder implies a 10" wheel; see that file).

tbl.pad_compound = { ...
    'Purple (150-12270K) -- for use with aluminum rotor'; ...
    'BP-28 racing compound (150-28-4908K)' };
tbl.pad_type = '4908';
tbl.pad_dims_in = [1.61, 1.78, 0.31]; % length x width x thickness

tbl.finish = 'Type III hard anodized billet aluminum body';
tbl.notes  = ['Central inlet, 4-corner bleed screws, internal fluid ' ...
    'crossover -- one caliper part works front/rear/left/right. ' ...
    'Heavy-wall stainless steel pistons.'];

end
