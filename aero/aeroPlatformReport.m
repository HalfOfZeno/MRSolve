function R = aeroPlatformReport(car, opts)
%AEROPLATFORMREPORT What the aero map does to the car as it moves (25 Oct 2026, gap 6).
%
%   R = aeroPlatformReport(car)
%   R = aeroPlatformReport(car, opts)   opts.V_mps (5:5:35), opts.axBrake_g (-1.5),
%                                       opts.axDrive_g (0.8), opts.allowSag_mm (10),
%                                       opts.map (use this map instead of car.aero.map),
%                                       opts.veh (reuse a built vehicle)
%
% The map (car.aero.map: ClA / CdA / CoP over front and rear ride height,
% aero/aeroMap.m) is only as useful as what it says about the car in
% motion, so this report converges the downforce with the ride heights the
% springs give (aero/aero_converged.m + tires/heave_travel.m) at each speed,
% steady, braking and driving, and reduces it to the numbers a suspension
% designer needs:
%
%   R.table           per speed: hF / hR (mm), ClA, CdA, CoP, downforce (N),
%                     front load share with and without aero
%   R.balanceDrift    front load share at Vmax minus at 10 m/s (+ = gains
%                     understeer with speed)
%   R.copBrake        CoP under braking minus steady at 25 m/s (+ = aero
%                     balance moves FORWARD under braking -> entry oversteer:
%                     the "nervous aero car", Katz ch. 6-7 / Milliken ch. 15)
%   R.sens            dClA/dhF, dClA/dhR (m^2 per mm), dCoP/dhF, dCoP/dhR
%                     (per mm) at the static ride heights; the effective
%                     pitch sensitivities per g the old scalar model used
%   R.stall           front ride height of peak ClA along the map and the
%                     margin from the static height to it (mm); NaN when the
%                     map has no interior peak
%   R.platform        the sag of each axle from 0 to Vmax (mm), and the
%                     wheel rate / ride frequency that would hold the sag
%                     to opts.allowSag_mm - the PLATFORM STIFFNESS REQUIREMENT
%                     that decides the ride-frequency targets of an aero car
%   R.lines           plain-language findings, incl. how to read a flat map
%
% Physics: downforce F = q ClA(hF, hR) with q = rho V^2 / 2; each axle sags
% under its share F cop / 2 k_w; the sag lowers the floor, which (ground
% effect, Katz 6.3) raises ClA until the underbody stalls - the fixed point
% aero_converged iterates. Under braking the longitudinal transfer adds
% m ax h / L to the front springs (less the anti-dive share), so the nose
% drops further and the CoP walks forward exactly when the rear is already
% unloaded. Wheel rate k_w = (2 pi f)^2 m_s per corner ties sag to the ride
% frequency f, which is why aero cars run 3+ Hz (Smith ch. 4).
if nargin < 2 || isempty(opts), opts = struct(); end
V = getfield_or(opts, 'V_mps', 5:5:35); V = V(:)';
axB = getfield_or(opts, 'axBrake_g', -1.5) * 9.81; axD = getfield_or(opts, 'axDrive_g', 0.8) * 9.81;
allow = getfield_or(opts, 'allowSag_mm', 10);
veh = getfield_or(opts, 'veh', []);
if isfield(opts, 'map') && ~isempty(opts.map), car.aero.map = opts.map; end
if isempty(veh), veh = build_vehicle(car); end
ap = veh.aero;
flat = ~isfield(ap, 'map') || ~isstruct(ap.map) || numel(unique(ap.map.ClA(:))) <= 1;
m = veh.mass_total; g = 9.81; W = m * g;
aF = getfield_or(veh, 'weight_dist_front', veh.Fz_front_static / (veh.Fz_front_static + veh.Fz_rear_static));
hF0 = getfield_or(ap, 'rideHeightFront_mm', 35); hR0 = getfield_or(ap, 'rideHeightRear_mm', 45);
% ---- steady, braking, driving at every speed ----
[Fd0, Fx0, h0, cop0] = aero_converged(veh, V, 0);
[FdB, ~, hB, copB] = aero_converged(veh, V, axB);
[FdD, ~, hD, copD] = aero_converged(veh, V, axD);
q = 0.5 * ap.rho_air * V.^2;
ClA = Fd0 ./ max(q, eps); CdA = Fx0 ./ max(q, eps);
shareNoAero = aF * ones(size(V));
shareAero = (W * aF + Fd0 .* cop0) ./ (W + Fd0);
R.table = table(V(:), V(:) * 3.6, h0(:, 1), h0(:, 2), ClA(:), CdA(:), cop0(:), Fd0(:), shareNoAero(:), shareAero(:), hB(:, 1), hB(:, 2), copB(:), hD(:, 1), hD(:, 2), copD(:), ...
    'VariableNames', {'V_mps', 'V_kmh', 'hF_mm', 'hR_mm', 'ClA', 'CdA', 'CoP', 'downforce_N', 'frontShareStatic', 'frontShareWithAero', ...
                      'hF_brake_mm', 'hR_brake_mm', 'CoP_brake', 'hF_drive_mm', 'hR_drive_mm', 'CoP_drive'});
R.balanceDrift = shareAero(end) - shareAero(1);
i25 = find(V >= 25, 1); if isempty(i25), i25 = numel(V); end
R.copBrake = copB(i25) - cop0(i25); R.copDrive = copD(i25) - cop0(i25);
R.noseDropBrake_mm = h0(i25, 1) - hB(i25, 1);
% ---- sensitivities at the static heights ----
d = 2;
[c1] = aeroMap(ap, hF0 + d, hR0); [c2] = aeroMap(ap, hF0 - d, hR0);
[~, ~, p1] = aeroMap(ap, hF0 + d, hR0); [~, ~, p2] = aeroMap(ap, hF0 - d, hR0);
[c3] = aeroMap(ap, hF0, hR0 + d); [c4] = aeroMap(ap, hF0, hR0 - d);
[~, ~, p3] = aeroMap(ap, hF0, hR0 + d); [~, ~, p4] = aeroMap(ap, hF0, hR0 - d);
R.sens = struct('dClA_dhF', (c1 - c2) / (2 * d), 'dClA_dhR', (c3 - c4) / (2 * d), 'dCoP_dhF', (p1 - p2) / (2 * d), 'dCoP_dhR', (p3 - p4) / (2 * d));
% the equivalent of the legacy scalar: CL change per g of braking at 25 m/s
ClAB = FdB(i25) / max(q(i25), eps);
R.sens.pitchSensitivity_CL_per_g = (ClAB / max(ClA(i25), eps) - 1) / abs(axB / g);
R.sens.pitchSensitivity_CoP_per_g = R.copBrake / abs(axB / g);
% ---- stall margin along the front height at the static rear height ----
R.stall = struct('hF_peak_mm', NaN, 'margin_mm', NaN);
if ~flat
    hf = linspace(min(ap.map.hF_mm), max(ap.map.hF_mm), 101);
    cl = aeroMap(ap, hf, hR0 * ones(size(hf)));
    [~, k] = max(cl);
    if k > 1 && k < numel(hf), R.stall.hF_peak_mm = hf(k); R.stall.margin_mm = hF0 - hf(k); end
end
% ---- platform requirement ----
k = veh.kin;
sagF = h0(1, 1) - h0(end, 1); sagR = h0(1, 2) - h0(end, 2);
FdF = Fd0(end) * cop0(end); FdR = Fd0(end) - FdF;
msF = getfield_or(getfield_or(car, 'derived', struct()), 'sprungCornerMassFront_kg', m * aF / 2 - 9);
msR = getfield_or(getfield_or(car, 'derived', struct()), 'sprungCornerMassRear_kg', m * (1 - aF) / 2 - 9);
kReqF = FdF / 2 / allow; kReqR = FdR / 2 / allow;                            % N/mm per corner
fNow = [sqrt(k.wheelRateF_Npmm * 1000 / msF), sqrt(k.wheelRateR_Npmm * 1000 / msR)] / (2 * pi);
fReq = [sqrt(kReqF * 1000 / msF), sqrt(kReqR * 1000 / msR)] / (2 * pi);
R.platform = struct('Vmax_mps', V(end), 'sagFront_mm', sagF, 'sagRear_mm', sagR, 'allowSag_mm', allow, ...
    'wheelRateNow_Npmm', [k.wheelRateF_Npmm, k.wheelRateR_Npmm], 'wheelRateRequired_Npmm', [kReqF, kReqR], ...
    'rideFreqNow_Hz', fNow, 'rideFreqRequired_Hz', fReq, 'downforceVmax_N', Fd0(end));
% ---- lines ----
L = {};
if flat
    L{end+1} = sprintf('Aero map: FLAT (%s) - ClA %.2f, CdA %.2f, CoP %.2f at every ride height. Ride-height and pitch effects below come from the load transfer only; load a CFD / tunnel map with aeroMapFromTable (or aeroMapExample for the typical shape) to see the ground effect.', getfield_or(ap.map, 'source', 'constants'), ClA(1), CdA(1), cop0(1));
else
    L{end+1} = sprintf('Aero map: %s. At static ride heights %g / %g mm: ClA %.2f, CdA %.2f, CoP %.2f; dClA/dhF %+.4f m^2/mm, dCoP/dhF %+.4f /mm, dClA/dhR %+.4f m^2/mm.', getfield_or(ap.map, 'source', 'map'), hF0, hR0, aeroMap(ap, hF0, hR0), CdA(1), cop0(1), R.sens.dClA_dhF, R.sens.dCoP_dhF, R.sens.dClA_dhR);
    if isfinite(R.stall.margin_mm)
        L{end+1} = sprintf('Underbody peak at hF = %.0f mm: %.0f mm of front sag before the floor stalls (the front runs at %.0f mm at %.0f km/h, %.0f mm under %.1f g braking).', R.stall.hF_peak_mm, R.stall.margin_mm, h0(end, 1), V(end) * 3.6, hB(i25, 1), abs(axB / g));
    end
end
L{end+1} = sprintf('Downforce %.0f N at %.0f km/h (%.0f %% of the weight): the car sags %.1f / %.1f mm front / rear on the current springs (%.1f / %.1f Hz).', Fd0(end), V(end) * 3.6, 100 * Fd0(end) / W, sagF, sagR, fNow);
L{end+1} = sprintf('Platform requirement: to hold the sag to %g mm at %.0f km/h the wheel rates must be %.1f / %.1f N/mm = ride frequencies %.1f / %.1f Hz (now %.1f / %.1f) - this, not comfort, is what sets an aero car''s spring targets (Smith ch. 4).', allow, V(end) * 3.6, kReqF, kReqR, fReq, fNow);
L{end+1} = sprintf('Balance with speed: front load share %.1f %% static -> %.1f %% at %.0f km/h with aero (%+.1f points): %s.', 100 * aF, 100 * shareAero(end), V(end) * 3.6, 100 * R.balanceDrift, ternary(R.balanceDrift > 0.005, 'the car gains understeer as it speeds up (CoP behind the mass balance)', ternary(R.balanceDrift < -0.005, 'the car LOSES understeer as it speeds up (CoP ahead of the mass balance) - fast-corner oversteer risk', 'speed-neutral')));
L{end+1} = sprintf('Braking at %.0f km/h, %.1f g: nose drops %.1f mm more, CoP moves %+.3f (%s); driving %.1f g: CoP %+.3f.', V(i25) * 3.6, abs(axB / g), R.noseDropBrake_mm, R.copBrake, ternary(R.copBrake > 0.01, 'forward - entry oversteer tendency, the map''s pitch sensitivity is what the dampers and anti-dive must manage', ternary(R.copBrake < -0.01, 'rearward - stable on entry', 'negligible')), axD / g, R.copDrive);
L{end+1} = sprintf('Equivalent scalar sensitivities for the legacy model: pitch_sensitivity_CL_per_g %+.3f, CoP %+.3f per g.', R.sens.pitchSensitivity_CL_per_g, R.sens.pitchSensitivity_CoP_per_g);
R.lines = L;
R.flat = flat;
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
