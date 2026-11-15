function c = mr005fAero(c, ClA)
%MR005FAERO (5 Nov 2026) put the MR005-F aero target on a car: ClA from reports/MR005F/aero_target.mat (or the given ClA),
% CdA = body 0.55 + ClA / 3.5 (the scan's added-downforce L/D, designAero / Katz)
root = suiteRoot();   % 15 Nov 2026: was three fileparts from tests/dev; one folder deeper it silently found no target
f = fullfile(root, 'reports', 'MR005F', 'aero_target.mat');
if nargin < 2 || isempty(ClA)
    if ~isfile(f), return, end
    AT = load(f); ClA = AT.target; CdAb = AT.CdAb; LD = AT.LD;
else
    CdAb = 0.55; LD = 3.5;
end
c.aero.CL = ClA / c.aero.A; c.aero.CD = (CdAb + ClA / LD) / c.aero.A;
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
