function car = carMR001(opts)
%CARMR001 The MR001 iteration: Midnight Racing's from-scratch car (25 Oct 2026).
%
%   car = carMR001()                          seed + every ledger value
%   car = carMR001(struct('applyLedger', false))   the bare seed
%
% MR001 discards every earlier suspension geometry (v6, the "fresh" 24 Oct
% design, the 2026-09 placeholders). What it keeps from carDefault is the
% STRUCTURE of the car struct and the suite's solver defaults, so every
% solver runs; what it owns is
%   - the geometry INPUTS as inputs (wheelbase, tracks, wheel radius ...),
%     no longer derived from a hardpoint set;
%   - a generic seed geometry (car/mr001/mr001Seed.m) at those inputs, so
%     the car assembles - it is NOT a design; the hardpoints are produced
%     by optimizeCorner (ranked, seed 'generic') / optimizeEverything once
%     the inputs are confirmed;
%   - the confirmation ledger (reports/MR001/ledger.json; mr001Ledger,
%     mr001Confirm, mr001Status): every input parameter starts
%     UNCONFIRMED and is walked through one by one; confirmed values are
%     applied here on top of the seed, so this function always returns
%     the current state of the iteration.
%
% Workflow
%   mr001Status                       what is open, in walk order
%   mr001Confirm('geometry.wheelbase_m', 1.535, 'team decision')
%   mr001Confirm('mass.components(2).mass_kg', 57.3, 'weighed 2026-10-30')
%   car = carMR001();  a = runAllEvents(car);          % any solver, as usual
%   [car, R] = optimizeEverything(car, ...)            % design the outputs
%
% The compliance model is 'derived' (structure/linkCompliance.m) because
% the seed's wishbones have a sane apex angle; the solvers therefore see
% the toe / camber the links give under load from day one.

if nargin < 1 || isempty(opts), opts = struct(); end
applyLedger = getfield_or(opts, 'applyLedger', true);

car = carDefault();                                  % structure + solver defaults only
car.meta = struct('name', 'MR001', 'iteration', 'MR001', ...
                  'suiteVersion', car.meta.suiteVersion, ...
                  'hardpointSet', 'MR001 generic seed - not a design (25 Oct 2026)', ...
                  'ledgerFile', mr001Ledger('file'));

%% Identity (strings the ledger tracks; confirm with mr001Confirm) ----------
car.tires.identity              = 'UNCONFIRMED - Hoosier-class 10 in slick assumed (tires/tire_params_prior.m)';
car.powertrain.engine.identity  = 'UNCONFIRMED - Honda CBR600RR 2006 (PC37) assumed';
car.powertrain.engine.dynoCsv   = 'powertrain/engine/cbr600rr_dyno.csv (unrestricted, 2006 bike, Akrapovic SuperFlow)';

%% Geometry INPUTS (were derived from the v6 hardpoints; now inputs) ---------
car.geometry.wheelbase_m  = 1.535;    % UNCONFIRMED (V.1.2 >= 1.525 m)
car.geometry.trackFront_m = 1.220;    % UNCONFIRMED
car.geometry.trackRear_m  = 1.180;    % UNCONFIRMED (V.1.3.2 >= 75 % of the larger track)
car.geometry.wheelRadius_m         = 0.2286;   % UNCONFIRMED - follows the tyre choice
car.geometry.tireSectionWidth_m    = 0.190;    % UNCONFIRMED
car.geometry.rimRadius_m           = 0.127;    % 10 in wheel - UNCONFIRMED
car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) + car.geometry.overallWidthAllowance_m;
car.sim.racingLine.margin_m = 0.3 + car.geometry.overallWidth_m / 2;

%% Seed geometry (NOT a design) ------------------------------------------
car.design.rearBumpSteerFirst = true;
[car.geometry.hpFront, car.geometry.hpRear] = mr001Seed(car);
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
car.structure.compliance.model = 'derived';

%% Chassis: unknown until the frame exists ---------------------------------
car.chassis.torsionalStiffness_NmPerDeg = inf;   % output of the 'chassis' stage (marginal returns); set a measured value once the frame is tested

car = carRederiveTotals(car);

%% Ledger: confirmed / candidate values win over everything above ----------
if applyLedger
    car = mr001Ledger('apply', car);
    % a confirmed geometry input moves the seed with it (the seed is a
    % function of the inputs); a designed geometry is stored by the
    % optimizer in reports/MR001 and loaded from there, not from the ledger
    [car.geometry.hpFront, car.geometry.hpRear] = mr001Seed(car);
    car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
    car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
    car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) + car.geometry.overallWidthAllowance_m;
    car.sim.racingLine.margin_m = 0.3 + car.geometry.overallWidth_m / 2;
    car = carRederiveTotals(car);
    % a DESIGNED geometry (saved by the optimizer runs in reports/MR001 as
    % MR001_geometry.mat: hpFront, hpRear, label) replaces the seed
    gf = fullfile(fileparts(car.meta.ledgerFile), 'MR001_geometry.mat');
    if isfile(gf)
        D = load(gf);
        car.geometry.hpFront = D.hpFront; car.geometry.hpRear = D.hpRear;
        car.meta.hardpointSet = getfield_or(D, 'label', 'MR001 designed geometry');
        car.geometry.wheelbaseBallJoint_mm = D.hpRear.lower.ballJoint0(1) - D.hpFront.lower.ballJoint0(1);
    end
end
end
