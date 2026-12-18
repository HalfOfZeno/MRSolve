function [veh, ggv, car] = fsQssVehicle(car)
%FSQSSVEHICLE The QSS vehicle and GGV envelope of a car exactly as the scorer builds them (opt/private/robustPoints.m
% lines 33-37): carRederiveTotals -> model 'qss' -> carDerive(..., 'standard') -> build_vehicle -> build_ggv(veh,
% car.sim.V_grid_mps). Used for the scored car (fsEventTimesQSS) and for the Tmin reference car (buildScoringContext), so
% both are simulated by the same chain.
%   car  in : car struct, setup final (car.derived is dropped and re-derived)
%   veh, ggv: build_vehicle / build_ggv outputs; car out: the derived car (its .sim.mesh_m / .sim.n_loops are used next)
car = carRederiveTotals(car); car.model = 'qss';
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
car = carDerive(car, 'standard');
veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
end
