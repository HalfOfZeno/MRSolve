function delta = complianceStub(forces, complianceCoeffs)
%COMPLIANCESTUB PLACEHOLDER elastokinematic (compliance) model.
%   Scaffold only - NOT populated with real compliance data. Intent: given
%   corner forces/moments (Fy lateral, Mz aligning, Fx longitudinal) and a
%   linear compliance-coefficient struct, return additional toe/camber
%   deltas to superimpose on the rigid kinematic result.
%
%   TODO (future expansion):
%     - Replace the linear per-coefficient model with a full compliance
%       matrix per corner (toe/camber/caster vs Fx/Fy/Fz/Mx/My/Mz),
%       ideally correlated against rig test or FEA data.
%     - Make coefficients nonlinear/force-dependent where test data shows
%       it (bushing compliance is rarely linear over the full force range).
%     - Wire into main/runSuspensionSweep.m once real coefficients exist,
%       via an explicit includeCompliance flag (kept OFF by default so the
%       rigid results this tool currently produces are never silently
%       altered).
if nargin < 2 || isempty(complianceCoeffs)
    complianceCoeffs = struct('toePerFy', 0, 'camberPerFy', 0, 'toePerMz', 0);
end
delta = struct();
delta.toeDeg    = complianceCoeffs.toePerFy * forces.Fy + complianceCoeffs.toePerMz * forces.Mz;
delta.camberDeg = complianceCoeffs.camberPerFy * forces.Fy;
delta.note = 'PLACEHOLDER linear compliance model - not yet validated against real data.';
end
