function P = massProperties(car)
%MASSPROPERTIES Mass, centre of gravity, inertias, unsprung mass and wheel
% inertia from the component table car.mass.components (mass/
% massComponents.m), with the driver row following car.mass.driver_kg.
%
%   P = massProperties(car)
%     P.total_kg, P.car_kg (total minus the driver), P.driver_kg
%     P.cg_mm [x y z] of everything (car frame: X rearward from the front
%       axle, Y left, Z up); P.frontFraction = 1 - x / wheelbase;
%       P.cgHeight_m
%     P.sprung_kg, P.sprungCg_mm: the sprung mass and its CG
%     P.Izz_kgm2: yaw inertia of EVERYTHING about the vertical through the
%       total CG (what the single-body yaw equation of the transient model
%       uses); P.Ixx_kgm2 / P.Iyy_kgm2: roll / pitch inertia of the SPRUNG
%       mass about car-parallel axes through the sprung CG (what the 7-DOF
%       body uses - its unsprung masses move separately). Parallel-axis
%       sums of the rows' own inertias and point-mass terms.
%     P.unsprung_kg (1x4, FL FR RL RR; a corner with no row = NaN),
%       P.unsprungPerCorner_kg (their mean), P.unsprungCgHeight_m (mass-
%       weighted), P.wheelInertia_kgm2 (mean of the corner rows' own
%       Iyy = spin inertia)
%     P.table: the rows as a MATLAB table (for the app and the report)
%     P.placeholderRows: how many rows are still PLACEHOLDER
C = car.mass.components;
iD = find(strcmpi({C.name}, 'Driver'), 1);
if ~isempty(iD), C(iD).mass_kg = car.mass.driver_kg; end
m = [C.mass_kg]; x = [C.x_mm]; y = [C.y_mm]; z = [C.z_mm];
sp = logical([C.sprung]);
L = car.geometry.wheelbase_m * 1000;
P.total_kg = sum(m);
P.driver_kg = 0; if ~isempty(iD), P.driver_kg = C(iD).mass_kg; end
P.car_kg = P.total_kg - P.driver_kg;
P.cg_mm = [m * x', m * y', m * z'] / P.total_kg;
P.frontFraction = 1 - P.cg_mm(1) / L;
P.cgHeight_m = P.cg_mm(3) / 1000;
P.sprung_kg = sum(m(sp));
P.sprungCg_mm = [m(sp) * x(sp)', m(sp) * y(sp)', m(sp) * z(sp)'] / max(P.sprung_kg, eps);
dx = (x - P.cg_mm(1)) / 1000; dy = (y - P.cg_mm(2)) / 1000;
P.Izz_kgm2 = sum([C.Izz_kgm2]) + m * (dx.^2 + dy.^2)';
sx = (x(sp) - P.sprungCg_mm(1)) / 1000; sy = (y(sp) - P.sprungCg_mm(2)) / 1000; sz = (z(sp) - P.sprungCg_mm(3)) / 1000;
Ixx = [C.Ixx_kgm2]; Iyy = [C.Iyy_kgm2];
P.Ixx_kgm2 = sum(Ixx(sp)) + m(sp) * (sy.^2 + sz.^2)';
P.Iyy_kgm2 = sum(Iyy(sp)) + m(sp) * (sx.^2 + sz.^2)';
corners = {'FL', 'FR', 'RL', 'RR'};
P.unsprung_kg = nan(1, 4); wI = nan(1, 4); zU = nan(1, 4);
for k = 1:4
    i = find(strcmpi({C.corner}, corners{k}));
    if isempty(i), continue, end
    P.unsprung_kg(k) = sum(m(i));
    wI(k) = sum(Iyy(i));
    zU(k) = m(i) * z(i)' / sum(m(i));
end
P.unsprungPerCorner_kg = mean(P.unsprung_kg, 'omitnan');
P.unsprungCgHeight_m = sum(P.unsprung_kg .* zU, 'omitnan') / max(sum(P.unsprung_kg, 'omitnan'), eps) / 1000;
P.wheelInertia_kgm2 = mean(wI, 'omitnan');
P.placeholderRows = nnz(strcmp({C.tag}, 'PLACEHOLDER'));
P.table = struct2table(C);
P.table.mass_kg = m(:);
end
