function c = fsApplyScoringConventions(car, sc)
%FSAPPLYSCORINGCONVENTIONS The scoring-car conventions of a context (ctx.scoringCar) applied to a copy of a car:
% compliance model, scoring redline, launch / traction control removed, aero configuration (at the CoP scoringCop gives:
% the static front weight fraction, or the car's own with sc.aeroCop = 'car', ledger L-S5-aeroCop), car.derived and
% car.sim.ayScale removed. tests/baseline/legacy_chain/mr005Score.m lines 11-13 + mr003FsDirect.m lines 6-8, same order. Applied to every
% scored car (fsScoreCar) and to the Tmin reference car (buildScoringContext).
%   car : car struct;  sc : ctx.scoringCar (.complianceModel, .redline_rpm rpm, .removeDriverControl, .aeroConfig,
%         optional .aeroCop 'staticWeight' (default) | 'car')
car.structure.compliance.model = sc.complianceModel; car.powertrain.engine.redline_rpm = sc.redline_rpm;
if sc.removeDriverControl && isfield(car.powertrain, 'control'), car.powertrain = rmfield(car.powertrain, 'control'); end
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
ao = struct(); cop = scoringCop(car, sc);
if ~isempty(cop), ao.cop = cop; end
c = aeroConfig(car, sc.aeroConfig, ao);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
if isfield(c.sim, 'ayScale'), c.sim = rmfield(c.sim, 'ayScale'); end
end
