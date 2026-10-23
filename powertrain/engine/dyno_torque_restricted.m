function T = dyno_torque_restricted(rpm, ep)
%DYNO_TORQUE_RESTRICTED Real dyno-measured torque curve [N*m], taken WITH
% the FSAE mandatory intake restrictor already installed -- i.e. this IS
% already the final, at-the-crank torque curve the restricted engine
% actually produces. No further de-rating is applied on top of it (that
% would double-restrict an already-restricted measurement).
%
%   T = dyno_torque_restricted(rpm, ep)
%
% Only called when ep.dyno_restricted_csv_path points to an existing
% 2-column CSV [RPM, Torque_Nm] (no header row expected -- readmatrix
% auto-detects the delimiter, same convention as import_gps_track.m's
% coordinate files). See engine_torque_restricted.m for how this path is
% selected ahead of the analytical unrestricted-curve + restrictor-model
% path, and engine_params_default.m for the file-path convention (mirrors
% the existing UNRESTRICTED override, ep.dyno_csv_path /
% cbr600rr_torque_unrestricted.m).
%
% Extrapolation note: like every torque-curve lookup in this codebase,
% pchip extrapolates past the CSV's own RPM range. Provide data spanning
% at least [idle_rpm, redline_rpm] (ideally a bit beyond both ends) to
% avoid relying on extrapolation during a lap -- wheel_force_at_speed.m's
% too-fast/too-slow fallbacks already keep queries near that range, but a
% narrow dyno sweep will still extrapolate for any RPM the sweep didn't
% cover.

d = readmatrix(ep.dyno_restricted_csv_path);
rpm_grid = d(:,1)';
T_grid   = d(:,2)';

T = interp1(rpm_grid, T_grid, rpm, 'pchip', 'extrap');
T = max(T, 0);

end
