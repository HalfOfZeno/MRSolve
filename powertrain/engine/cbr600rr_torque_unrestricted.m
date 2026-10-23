function T = cbr600rr_torque_unrestricted(rpm, ep)
%CBR600RR_TORQUE_UNRESTRICTED Stock (no restrictor) torque curve [N*m].
%   T = cbr600rr_torque_unrestricted(rpm, ep)
%
% If ep.dyno_csv_path points to an existing 2-column CSV [RPM, Torque_Nm]
% of real (unrestricted / restrictor-corrected) dyno data, that is
% interpolated instead. Otherwise a smooth placeholder curve is used,
% shaped/calibrated to hit the publicly claimed stock figures:
%   peak torque  64 N*m  @ 11,000 rpm
%   peak power   87 kW (117 bhp) @ 13,000 rpm  (check: T*omega at 13000
%       rpm with the table below gives ~87.3 kW)
%
% Replace with your own dyno pull whenever you have one -- see
% engine_params_default.m ("dyno_csv_path"). As of 2026-09-24, the
% default `dyno_csv_path` points at `engine/cbr600rr_dyno.csv`: real
% stock 2006 CBR600RR data, vector-extracted from an Akrapovic SuperFlow
% chassis-dyno graph (25 May 2006, stock exhaust) -- see
% THEORY_AND_DESIGN_GUIDE.md sec.8.1/18 for the full provenance and why
% the torque column there is already CRANK torque (measured rear-wheel
% power divided by engine angular speed, divided by the motorcycle's own
% 0.92 drivetrain efficiency -- so nothing downstream should divide by a
% drivetrain efficiency again).
%
% RPM RANGE (added 2026-09-24): the real CSV covers 2,800-14,400 rpm.
% Query points outside that range are CLAMPED to the nearest end rather
% than extrapolated (`pchip` extrapolation, used before this change, can
% behave non-physically past the edge of real data) -- warned once per
% MATLAB session, not on every call. Separately, if ep.redline_rpm
% exceeds the CSV's own max RPM, that's warned once too: it means the
% operating range this simulation actually uses runs past the end of
% real dyno data, and the top of the torque curve there is a clamped
% extrapolation, not a measurement -- see THEORY_AND_DESIGN_GUIDE.md
% sec.18.

persistent warned_clamp warned_redline
if isempty(warned_clamp),   warned_clamp = false;   end
if isempty(warned_redline), warned_redline = false;  end

use_csv = nargin >= 2 && ~isempty(ep) && isfield(ep, 'dyno_csv_path') && isfile(ep.dyno_csv_path);

if use_csv
    d = readmatrix(ep.dyno_csv_path); % readmatrix auto-skips the non-numeric header row
    rpm_grid = d(:,1)';
    T_grid   = d(:,2)';
else
    rpm_grid = [   0  1000  2000  3000  4000  5000  6000  7000  8000 ...
                 9000 10000 11000 12000 13000 14000 15000 15500 16000];
    T_grid   = [   0    15    30    42    50    55  58.5    61    63 ...
                   64  63.6    64  63.8  64.1    56    44    32     5];
end

rpm_min = min(rpm_grid); rpm_max = max(rpm_grid);
rpm_clamped = min(max(rpm, rpm_min), rpm_max);

if ~warned_clamp && any(rpm_clamped(:) ~= rpm(:))
    warning('cbr600rr_torque_unrestricted:clamp', ...
        ['Query RPM outside the dyno curve''s range [%.0f, %.0f] -- clamping to the ', ...
         'nearest end rather than extrapolating (this warning fires once per MATLAB session).'], ...
        rpm_min, rpm_max);
    warned_clamp = true;
end

T = interp1(rpm_grid, T_grid, rpm_clamped, 'pchip');
T = max(T, 0);

if use_csv && nargin >= 2 && ~isempty(ep) && isfield(ep, 'redline_rpm') ...
        && ep.redline_rpm > rpm_max && ~warned_redline
    warning('cbr600rr_torque_unrestricted:redlineBeyondData', ...
        ['ep.redline_rpm (%.0f) exceeds the dyno curve''s max RPM (%.0f): the top of the ', ...
         'operating range this simulation actually uses is a CLAMPED extrapolation, not ', ...
         'measured data (this warning fires once per MATLAB session).'], ...
        ep.redline_rpm, rpm_max);
    warned_redline = true;
end

end
