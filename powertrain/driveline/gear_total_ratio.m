function ratio = gear_total_ratio(gear, dl)
%GEAR_TOTAL_RATIO Overall reduction (engine RPM / wheel RPM) for a gear.
ratio = dl.primary_reduction .* dl.gear_ratios(gear) .* dl.final_drive;
end
