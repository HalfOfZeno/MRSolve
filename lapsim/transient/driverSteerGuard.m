function [dCmd, frontLimited] = driverSteerGuard(dCmd, delta, aF, alphaPk, maxSteer)
%DRIVERSTEERGUARD Keep the commanded steer inside the band that holds the
% front tyres at or below their peak slip angle. Steering past the peak
% only loses front grip (the classic understeer spiral of a path-following
% driver: running wide -> more steer -> less grip -> wider), and counter-
% steering past it in a slide loses the correcting force the same way.
%
%   [dCmd, frontLimited] = driverSteerGuard(dCmd, delta, aF, alphaPk, maxSteer)
%     dCmd     : raw steer command [rad]
%     delta    : current road-wheel steer [rad]
%     aF       : current (load-weighted) front slip angle [deg], the model's
%                sign convention (positive = tyre pushed to the left)
%     alphaPk  : the front tyre's peak slip angle [deg] (> 0)
%     maxSteer : rack / driver limit [rad]
%   The front slip angle follows the steer one-to-one (alpha_f = delta -
%   atan((v + a r)/u)), so the steer may move by at most (alphaPk - aF) up
%   and (alphaPk + aF) down before a front tyre passes its peak.
lo = delta + deg2rad(-alphaPk - aF);
hi = delta + deg2rad( alphaPk - aF);
dCmd = min(max(dCmd, lo), hi);
dCmd = min(max(dCmd, -maxSteer), maxSteer);
frontLimited = abs(aF) > 0.95 * alphaPk;
end
