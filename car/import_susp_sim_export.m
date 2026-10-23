function [args, pkg] = import_susp_sim_export(summaryCsvPath)
%IMPORT_SUSP_SIM_EXPORT Read the FSAE_Suspension_Sim hand-off file
% (metrics/exportVehicleDynamicsForLTS.m there, <name>_summary.csv) and
% return build_vehicle name/value overrides, so both projects run on ONE
% set of suspension-derived numbers (added 2026-09-24, independent review
% R1-S5 -- before this the hand-off was manual and mixed N/mm with lb/in).
%
%   args = import_susp_sim_export('..\FSAE_Suspension_Sim\ltsExport_summary.csv');
%   veh  = build_vehicle(args{:});
%
%   Overrides returned (LTS field names and units):
%     wheelbase, track_front, track_rear                [m]
%     roll_center_height_front_m, roll_center_height_rear_m [m]
%     roll_camber_coeff_front/_rear (when exported)     [deg/deg]
%     LLTD_front   -- the ELASTIC (roll-stiffness) split, which is exactly
%                     how tires/four_corner_loads.m uses it, and
%     roll_gradient_deg_per_g -- both ONLY if the export's motionRatioValid
%                     flag is set (a damper that extends in bump makes the
%                     stiffness numbers meaningless)
%   pkg : every column of the CSV as a struct (e.g. springRateFront_lbin,
%         motionRatioFrontAbs, arbStiffnessFront_Nm_per_rad), in case you
%         want to call sim/roll_stiffness_from_springs.m yourself.
%
% The Suspension Sim's spring rates, bellcrank and ARB are still
% placeholders there -- LLTD_front inherits that; the geometry (wheelbase,
% tracks, roll centres) comes from the hardpoints.

fid = fopen(summaryCsvPath, 'r');
if fid < 0
    error('import_susp_sim_export:noFile', 'Cannot open %s.', summaryCsvPath);
end
cleaner = onCleanup(@() fclose(fid));
header = strtrim(fgetl(fid));
values = strtrim(fgetl(fid));
names = strsplit(header, ',');
nums  = str2double(strsplit(values, ','));
if numel(names) ~= numel(nums) || any(isnan(nums))
    error('import_susp_sim_export:badFile', 'Unexpected format in %s (one header row + one numeric row expected).', summaryCsvPath);
end
pkg = cell2struct(num2cell(nums(:)), names(:), 1);

need = {'wheelbase_m', 'track_front_m', 'track_rear_m', 'roll_center_height_front_m', ...
        'roll_center_height_rear_m', 'LLTD_front'};
missing = need(~isfield(pkg, need));
if ~isempty(missing)
    error('import_susp_sim_export:missingColumns', 'Missing column(s) %s -- re-export with the current Suspension Sim.', strjoin(missing, ', '));
end
args = {'wheelbase', pkg.wheelbase_m, 'track_front', pkg.track_front_m, 'track_rear', pkg.track_rear_m, ...
        'roll_center_height_front_m', pkg.roll_center_height_front_m, ...
        'roll_center_height_rear_m', pkg.roll_center_height_rear_m};
% camber in roll: geometry-only, always taken when present
if isfield(pkg, 'roll_camber_coeff_front') && isfield(pkg, 'roll_camber_coeff_rear')
    args = [args, {'roll_camber_coeff_front', pkg.roll_camber_coeff_front, ...
                   'roll_camber_coeff_rear',  pkg.roll_camber_coeff_rear}];
end
% stiffness-derived numbers only if the Suspension Sim says its damper
% installation is valid (motionRatioValid; files without the column are
% older exports and are taken as valid)
valid = ~isfield(pkg, 'motionRatioValid') || pkg.motionRatioValid ~= 0;
if valid
    args = [args, {'LLTD_front', pkg.LLTD_front}];
    if isfield(pkg, 'roll_gradient_deg_per_g')
        args = [args, {'roll_gradient_deg_per_g', pkg.roll_gradient_deg_per_g}];
    end
else
    warning('import_susp_sim_export:invalidStiffness', ['The export flags its damper installation as invalid ', ...
        '(damper extends in bump): LLTD_front and roll_gradient_deg_per_g were NOT imported.']);
end
end
