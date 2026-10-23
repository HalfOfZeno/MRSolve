function s = structureDefaults()
%STRUCTUREDEFAULTS The suspension-structure settings (14 Oct 2026): the
% design load factors on top of the lap sim's own peaks, the safety factor,
% the tube material and catalogue. Lives in car.structure (carDefault), so
% the app and the registry can edit the factors.
%
%   s.loadFactors   bumpG (vertical g on one wheel, V.3.1.1-style bump
%                   case), curbVerticalG + curbLateralG (a curb strike:
%                   vertical + inboard lateral on one wheel), ggvMargin
%                   (multiplier on the lap sim's peak accelerations, 1 =
%                   as simulated)
%   s.safetyFactor  on yield and on Euler buckling of every tube
%   s.bucklingK     effective-length factor (1 = pinned-pinned rod ends)
%   s.material      4130 normalised: E, yield, density
%   s.catalogue     round tubes [OD mm, wall mm] (4130 imperial sizes)
%   s.speeds_mps    the speeds the lap-sim peaks are taken over
s.loadFactors = struct('bumpG', 3.0, 'curbVerticalG', 3.0, 'curbLateralG', 2.0, 'ggvMargin', 1.0);   % PLACEHOLDER design factors (typical FSAE)
s.safetyFactor = 2.0;                % PLACEHOLDER (teams use 1.5-3)
s.bucklingK = 1.0;
s.material = struct('name', '4130 normalised', 'E_MPa', 205e3, 'yield_MPa', 435, 'density_kgm3', 7850);
od = [12.7 15.875 19.05 22.225 25.4];  wall = [0.889 1.245 1.651];           % 1/2, 5/8, 3/4, 7/8, 1 in; 0.035, 0.049, 0.065 in
[O, W] = ndgrid(od, wall);
s.catalogue = [O(:), W(:)];
s.speeds_mps = [10 15 20 25 30];
end
