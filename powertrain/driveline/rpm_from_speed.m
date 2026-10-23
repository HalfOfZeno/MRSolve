function rpm = rpm_from_speed(V, gear, dl, r_wheel)
%RPM_FROM_SPEED Engine RPM for vehicle speed V [m/s] in a given gear.
omega_wheel = V ./ r_wheel;               % rad/s
ratio = gear_total_ratio(gear, dl);
omega_engine = omega_wheel .* ratio;      % rad/s
rpm = omega_engine .* 60 ./ (2*pi);
end
