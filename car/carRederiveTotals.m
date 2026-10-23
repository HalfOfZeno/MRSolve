function car = carRederiveTotals(car)
%CARREDERIVETOTALS Recompute the car fields that are sums of other fields
% (total mass, overall width) after any parameter edit - the app editor,
% the sweeps and the optimizers all call this after setNested so a car is
% never run with a stale total.
%
% 14 Oct 2026 - the mass model: when car.mass.useComponents is true the
% scalar mass properties (car_kg, frontFraction, cgHeight_m, Izz / Ixx /
% Iyy, unsprung mass and CG height, wheel inertia) are DERIVED from the
% component table car.mass.components (mass/massProperties.m) and the
% values applied are remembered in car.mass.fromComponents. An explicit
% edit of one of those scalars afterwards (a sweep over mass.cgHeight_m, an
% app edit, an optimizer variable) is detected as a difference from the
% remembered value and WINS: the car switches to useComponents = false so
% the edit is not silently overwritten, and the table becomes a record
% only (the app says so). Edit the table instead to keep the model live.
if isfield(car.mass, 'useComponents') && car.mass.useComponents && isfield(car.mass, 'components')
    fields = {'car_kg', 'frontFraction', 'cgHeight_m', 'Izz_kgm2', 'Ixx_kgm2', 'Iyy_kgm2', ...
              'unsprungPerCorner_kg', 'unsprungCgHeight_m', 'wheelInertia_kgm2'};
    edited = false;
    if isfield(car.mass, 'fromComponents')
        for k = 1:numel(fields)
            f = fields{k};
            if isfield(car.mass, f) && isfield(car.mass.fromComponents, f) && abs(car.mass.(f) - car.mass.fromComponents.(f)) > 1e-9 * max(1, abs(car.mass.(f)))
                edited = true;
            end
        end
    end
    if edited
        car.mass.useComponents = false;          % the explicit scalar edit wins (see header)
    else
        P = massProperties(car);
        for k = 1:numel(fields)
            car.mass.(fields{k}) = P.(fields{k});
            car.mass.fromComponents.(fields{k}) = P.(fields{k});
        end
    end
end
car.mass.total_kg = car.mass.car_kg + car.mass.driver_kg;
car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) + car.geometry.overallWidthAllowance_m;
end
