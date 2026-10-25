function car = mr001Set(car, path, value)
%MR001SET Write a ledger path onto the car struct.
% Ledger paths are registry paths (util/setNested.m syntax, an index only
% on the last element) plus the component-table form
% 'mass.components(k).field', which setNested cannot address.
t = regexp(path, '^mass\.components\((\d+)\)\.(\w+)$', 'tokens', 'once');
if ~isempty(t)
    k = str2double(t{1});
    car.mass.components(k).(t{2}) = value;
    if strcmp(t{2}, 'mass_kg') || endsWith(t{2}, '_mm')
        car.mass.components(k).tag = 'REAL';
    end
    car.mass.useComponents = true;
    car = carRederiveTotals(car);
    return
end
car = setNested(car, path, value);
if startsWith(path, 'mass.driver_kg'), car = carRederiveTotals(car); end
if startsWith(path, 'powertrain.driveline.gear_ratios')
    car.powertrain.driveline.n_gears = numel(car.powertrain.driveline.gear_ratios);
end
end
