function [ay_max, ax_accel_max, ax_brake_max] = ggv_lookup(V, ggv)
%GGV_LOOKUP Interpolate the pre-built GGV envelope at arbitrary speed(s) V.
V = max(V, ggv.V(1));
V = min(V, ggv.V(end));
ay_max       = interp1(ggv.V, ggv.ay_max,       V, 'linear', 'extrap');
ax_accel_max = interp1(ggv.V, ggv.ax_accel_max, V, 'linear', 'extrap');
ax_brake_max = interp1(ggv.V, ggv.ax_brake_max, V, 'linear', 'extrap');
end
