function car = mr001PlaceWheels(car)
%MR001PLACEWHEELS Put the four wheel-assembly rows of the component table at
% the wheel centres the geometry inputs define (x = 0 / wheelbase, y =
% +-track/2, z = loaded radius). Their positions are inputs, not layout
% variables; the rows' masses are confirmed separately in the ledger.
C = car.mass.components;
wb = car.geometry.wheelbase_m * 1000; tf = car.geometry.trackFront_m * 500; tr = car.geometry.trackRear_m * 500;
z = car.geometry.wheelRadius_m * 1000;
pos = struct('FL', [0 tf z], 'FR', [0 -tf z], 'RL', [wb tr z], 'RR', [wb -tr z]);
for k = 1:numel(C)
    c = C(k).corner;
    if ~isempty(c) && isfield(pos, c)
        C(k).x_mm = pos.(c)(1); C(k).y_mm = pos.(c)(2); C(k).z_mm = pos.(c)(3);
    end
end
car.mass.components = C;
end
