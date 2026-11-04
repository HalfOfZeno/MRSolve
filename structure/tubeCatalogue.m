function T = tubeCatalogue(opts)
%TUBECATALOGUE Round steel tubes that are easy to buy, with their section properties and the rule classes each one
% satisfies (4 Nov 2026, MR004 frame-member optimiser).
%   T = tubeCatalogue()            all families
%   T = tubeCatalogue(opts)        opts.family 'imperial' | 'metric' | 'any' (default 'any'), opts.maxTier (default 2),
%                                  opts.ruleset 'FS2027' (default, MR005: FS T 3.2.1 Table 2 only - NO OD minimum) |
%                                  'FSAE2027' (the former 'both rulebooks' classes: + OD >= 25)
%   T table: sku, family, tier, od_mm, wall_mm, A_mm2, I_mm4, Z_mm3, J_mm4, kgPerM, classA, classB, classC, note
% MATERIAL. FS 2027 T 3.2.2: primary-structure steel tube must be UNALLOYED carbon steel (<= 0.3 % C, 1.7 % Mn, 0.6 %
% any other element) - 4130 chromoly (~1 % Cr) is an "alternative material" there and needs tests and documentation in
% the SES (T 3.4.3). So the catalogue is carbon steel: AISI 1020 / 1026 DOM (imperial) or EN 10305-1/-2 E235 / E355
% precision tube (metric). The SES uses the rulebook properties regardless (FSAE F.3.4.2 / FS T 3.2.4: E 200 GPa,
% Sy 305 MPa, Su 365 MPa; welded Sy 180 MPa, Su 300 MPa).
% RULE CLASSES (FS 2027 T 3.2.1 Table 2; the OD >= 25 column applies only with ruleset 'FSAE2027'):
%   A  wall >= 2.0, A >= 173 mm2, I >= 11320 mm4, OD >= 25        hoops, shoulder-harness bar
%   B  wall >= 1.2, A >= 119 mm2 (FS T 3.2.1; FSAE 114), I >= 8509, OD >= 25   bulkhead, SIS, braces, harness attachment
%   C  wall >= 1.2, A >= 91 mm2, I >= 6695 mm4, OD >= 25          FBHS, MH bracing supports, structural tubing
%   anything else is non-structural (FSAE F.3.3, FS T 3.2.5) - usable where no rule asks for a class.
% Note: 25.4 x 1.6 (the FSAE "Size B" example) has I = 8508.8 mm4, 0.2 mm4 under 8509 - it is NOT listed; use
% 1.000 x 0.065 (25.4 x 1.65).
% TIERS: 1 = stocked by most tube suppliers in that family, 2 = common but check stock, 3 = special order.
if nargin < 1 || isempty(opts), opts = struct(); end
fam = getfield_or(opts, 'family', 'any'); maxTier = getfield_or(opts, 'maxTier', 2);
odMin = 0; if strcmpi(getfield_or(opts, 'ruleset', 'FS2027'), 'FSAE2027'), odMin = 25; end   % FS T 3.2.1: no OD minimum
in = 25.4;
rows = {
 % sku              family      tier  OD          wall
 '1.000x0.035'     'imperial'  1     1.000*in    0.035*in
 '1.000x0.049'     'imperial'  1     1.000*in    0.049*in
 '1.000x0.065'     'imperial'  1     1.000*in    0.065*in
 '1.000x0.083'     'imperial'  1     1.000*in    0.083*in
 '1.000x0.095'     'imperial'  1     1.000*in    0.095*in
 '1.000x0.120'     'imperial'  1     1.000*in    0.120*in
 '1.125x0.049'     'imperial'  2     1.125*in    0.049*in
 '1.125x0.065'     'imperial'  2     1.125*in    0.065*in
 '1.250x0.049'     'imperial'  1     1.250*in    0.049*in
 '1.250x0.065'     'imperial'  1     1.250*in    0.065*in
 '1.250x0.083'     'imperial'  1     1.250*in    0.083*in
 '1.375x0.049'     'imperial'  2     1.375*in    0.049*in
 '0.750x0.035'     'imperial'  1     0.750*in    0.035*in
 '0.750x0.049'     'imperial'  1     0.750*in    0.049*in
 '0.750x0.065'     'imperial'  1     0.750*in    0.065*in
 '0.625x0.035'     'imperial'  1     0.625*in    0.035*in
 '0.625x0.049'     'imperial'  1     0.625*in    0.049*in
 '25x1.0'          'metric'    1     25          1.0
 '25x1.5'          'metric'    1     25          1.5
 '25x2.0'          'metric'    1     25          2.0
 '25x2.5'          'metric'    1     25          2.5
 '25x3.0'          'metric'    1     25          3.0
 '30x1.5'          'metric'    1     30          1.5
 '30x2.0'          'metric'    1     30          2.0
 '35x1.5'          'metric'    2     35          1.5
 '20x1.0'          'metric'    1     20          1.0
 '20x1.5'          'metric'    1     20          1.5
 '20x2.0'          'metric'    1     20          2.0
 '16x1.0'          'metric'    1     16          1.0
 '16x1.5'          'metric'    1     16          1.5};
sku = rows(:, 1); family = rows(:, 2); tier = cell2mat(rows(:, 3)); D = cell2mat(rows(:, 4)); t = cell2mat(rows(:, 5));
d = D - 2 * t; A = pi / 4 * (D.^2 - d.^2); I = pi / 64 * (D.^4 - d.^4); Z = I ./ (D / 2); J = 2 * I;
% density and documented strength by family (4 Nov 2026, MR005-F research): AISI 1020 / 1026 DOM 7.87 g/cm3, cold
% drawn Sy 380 / Su 460 MPa (MakeItFrom, cold-drawn 1020); EN 10305 E355 7.85 g/cm3 (the tube standards' nominal-mass
% density), ReH >= 355 / Rm 490-630 MPa (EN 10305-1). FS T 3.2.4 caps the SES at E 200 GPa, Sy 305, Su 365 (welded Sy 180,
% Su 300) "or the documented value, whichever is lower" - so a stronger grade earns nothing in the SES, and the frame's
% sizing checks (welded yield, EN 1993-1-9 weld fatigue classes) do not rise with parent strength. 4130 (normalized: 7.85
% g/cm3, Sy 440 / Su 670 MPa) is an FS T 3.2.2 alternative material for the primary structure (T 3.4.3 tests) - not listed.
imp = strcmp(family, 'imperial'); rho = 7850 * ones(size(A)); rho(imp) = 7870;
material = repmat({'EN 10305 E355'}, size(A)); material(imp) = {'AISI 1020 DOM'};
SyDoc = 355 * ones(size(A)); SyDoc(imp) = 380; SuDoc = 490 * ones(size(A)); SuDoc(imp) = 460;
kgPerM = A * 1e-6 .* rho;
classA = t >= 2.0 - 1e-9 & A >= 173 & I >= 11320 & D >= odMin - 1e-9;   % FS T 3.2.1 row 1
classB = t >= 1.2 - 1e-9 & A >= 119 & I >= 8509 & D >= odMin - 1e-9;    % FS T 3.2.1 row 2
classC = t >= 1.2 - 1e-9 & A >= 91 & I >= 6695 & D >= odMin - 1e-9;     % FS T 3.2.1 row 3 (below it: T 3.2.5 non-structural)
T = table(sku, family, tier, D, t, A, I, Z, J, kgPerM, classA, classB, classC, material, rho, SyDoc, SuDoc, 'VariableNames', ...
    {'sku', 'family', 'tier', 'od_mm', 'wall_mm', 'A_mm2', 'I_mm4', 'Z_mm3', 'J_mm4', 'kgPerM', 'classA', 'classB', 'classC', 'material', 'rho_kgm3', 'SyDoc_MPa', 'SuDoc_MPa'});
keep = T.tier <= maxTier;
if ~strcmp(fam, 'any'), keep = keep & strcmp(T.family, fam); end
T = sortrows(T(keep, :), 'kgPerM');
end
