function [car, log] = applyFundamentals(car)
%APPLYFUNDAMENTALS pre-MRSolve "fundamentals" mode (5 Nov 2026, team decision after MR005-F): strip the corner-solve
% constraints that were layered on from MR002 to MR005 and return the solve to the MR001 formulation - the suspension is
% optimised for points inside the generic packaging envelope, and clearances, tabs and frame fit become POST-CHECKS
% (as the MR003 handoff 6.2 already recommended), with the frame drawn to the pickups afterwards.
%
%   [car, log] = applyFundamentals(car)       log = cellstr of what was removed (for the report)
%
% WHY (MR005-F diagnosis): with the stations frozen and the inboard pickup Y pinned to the frame side + a 6 mm tab window
% (191.5 + 29.8..35.7 mm), 11 of 24 front pickup coordinates sat on their bounds; holding the roll-centre band on top left
% roll camber at 0.91-1.28 deg/deg against 0.60 unconstrained - 6-10 FS points. Each layer was right on its own; together
% they left no room for the points-priced geometry.
%
% KEPT (fundamentals): FS 2027 scoring and rules (rules layer = check), the ranked points order (rankedTargets default:
% roll camber first, rear bump steer first), the generic packaging box of rankedCornerVariables (pickups between the
% frame side + the suite default standoff [15 40] mm and the SIS height band), upright-in-rim, apex / kingpin / heave
% camber / tyre and ground clearance, the hairpin (D.11.1.1.d) and positive trail, the rack box ahead of the Front Hoop
% (MR001 input), the actuation box (MR001 input), motion-ratio / progression targets.
% REMOVED (solve constraints -> post-checks):
%   chassis.cornerBoxFront_mm / cornerBoxRear_mm      per-point frame boxes (MR002), i.e. pickups tied to frozen stations
%   chassis.pickupStandoff_mm                         tab window narrowed to the MM-5 [17.1 23] + r -> suite default [15 40]
%   chassis.lowerMfFloorLineFront_mm                  FLFAI on its post above the rail (MR004)
%   chassis.actuationPointZFront/Rear_mm              actuation Z bands from tube lines (MR003 v2c / MR004)
%   chassis.actuationKeepOutFront/Rear                tube clearance, node windows, keep-out boxes, lever caps (MR003-MR005)
%   design.toeLinkCap / maxToeLinkRatio               toe-link capacity constraint (MR003)
%   design.bandsFirst / bandsOrder / frontBumpSteerFirst / holdBumpSteer / bumpSteerTol*   ordering overrides (MR004-MR005)
log = {};
rmc = {'cornerBoxFront_mm', 'cornerBoxRear_mm', 'lowerMfFloorLineFront_mm', 'actuationPointZFront_mm', 'actuationPointZRear_mm', ...
       'actuationKeepOutFront', 'actuationKeepOutRear'};
for k = 1:numel(rmc)
    if isfield(car.chassis, rmc{k}), car.chassis = rmfield(car.chassis, rmc{k}); log{end + 1} = ['chassis.' rmc{k}]; end %#ok<AGROW>
end
if isfield(car.chassis, 'pickupStandoff_mm'), log{end + 1} = sprintf('chassis.pickupStandoff_mm %s -> [15 40] (suite default, car/carToVp)', mat2str(car.chassis.pickupStandoff_mm, 4)); end
car.chassis.pickupStandoff_mm = [15 40];
rmd = {'toeLinkCap', 'maxToeLinkRatio', 'bandsFirst', 'bandsOrder', 'frontBumpSteerFirst', 'holdBumpSteer', 'bumpSteerTolFront', 'bumpSteerTolRear'};
for k = 1:numel(rmd)
    if isfield(car.design, rmd{k}), car.design = rmfield(car.design, rmd{k}); log{end + 1} = ['design.' rmd{k}]; end %#ok<AGROW>
end
car.design.fundamentals = true;
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
end
