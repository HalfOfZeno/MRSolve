function [hpF, hpR] = carHardpoints(car)
%CARHARDPOINTS Left-front / left-rear hardpoint structs of a car, with the
% setup-level fields that live on the hardpoint struct (static camber, tyre
% radius/width) synchronised from car.setup / car.geometry so there is one
% source of truth.
hpF = car.geometry.hpFront;
hpR = car.geometry.hpRear;
hpF.wheel.staticCamber0 = car.setup.staticCamberFront_deg;
hpR.wheel.staticCamber0 = car.setup.staticCamberRear_deg;
hpF.wheel.staticRadius  = car.geometry.wheelRadius_m * 1000;
hpR.wheel.staticRadius  = car.geometry.wheelRadius_m * 1000;
hpF.wheel.width         = car.geometry.tireSectionWidth_m * 1000;
hpR.wheel.width         = car.geometry.tireSectionWidth_m * 1000;
end
