function [k, info] = ayCalibration(car, V, mmdOpts)
%AYCALIBRATION Scale factor that brings the QSS pure lateral limit (solve_ay_limit, every tyre at its own peak) to the
% yaw-moment-diagram trimmed limit of the same car (yawMomentDiagram: 4 wheels, slip angles, toe/Ackermann/roll steer,
% camber, aero) - 3 Nov 2026. The MMM is the steady-state reference (Milliken RCVD ch. 8); the QSS keeps its event
% machinery. Use: car.sim.ayScale = ayCalibration(car) before running events.
%   [k, info] = ayCalibration(car)        V default 15 m/s (scalar k)
%   [k, info] = ayCalibration(car, V)     vector V -> struct k.V / k.k
%   [k, info] = ayCalibration(car, V, mmdOpts)   mmdOpts passed to yawMomentDiagram (e.g. a one-sided grid); a function
%                                               handle @(car, V) gives per-speed options (e.g. @mmdOneSided)
if nargin < 2 || isempty(V), V = 15; end
if nargin < 3, mmdOpts = struct(); end
car = carDerive(car, 'standard');
if isfield(car.sim, 'ayScale'), car.sim = rmfield(car.sim, 'ayScale'); end
veh = build_vehicle(car); ayQ = solve_ay_limit(veh, V) / 9.81;
ayM = nan(size(V));
for i = 1:numel(V), if isa(mmdOpts, 'function_handle'), mo = mmdOpts(car, V(i)); else, mo = mmdOpts; end
    m = yawMomentDiagram(car, V(i), mo); ayM(i) = m.ayMaxTrim_g; end
kk = ayM ./ ayQ;
if isscalar(V), k = kk; else, k = struct('V', V(:)', 'k', kk(:)'); end
info = struct('V', V, 'ayQSS_g', ayQ, 'ayMMM_g', ayM, 'k', kk);
end
