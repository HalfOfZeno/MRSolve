function V = speed_from_rpm(rpm, gear, dl, r_wheel)
%SPEED_FROM_RPM Vehicle speed [m/s] for a given engine RPM and gear.
omega_engine = rpm .* 2*pi ./ 60;
ratio = gear_total_ratio(gear, dl);
omega_wheel = omega_engine ./ ratio;
V = omega_wheel .* r_wheel;
end
