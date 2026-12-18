function [cF, cR, src] = carCompliance_nvOrig(car)
%CARCOMPLIANCE The elastokinematic compliance the solvers should use for
% this car (24 Oct 2026) - ONE place both the QSS (camber_to_ground) and the
% transient model (transientBuildModel) read it from.
%
%   [cF, cR, src] = carCompliance(car)
%     cF, cR  structs: toePerFy, camberPerFy (deg/N of outboard lateral
%             force), toePerFx, camberPerFx (deg/N of forward force), toePerMz
%     src     'derived'  from the structure (structure/linkCompliance.m, in
%                        car.derived.complianceFront/Rear) when
%                        car.structure.compliance.model is 'derived' (default)
%             'manual'   the hp.compliance coefficients (rig measurements, or
%                        the PLACEHOLDER zeros) when the model is 'manual'
%             'rigid'    model 'rigid': every coefficient zero
% Teaching note: "rigid" is what a kinematics program shows; "derived" is
% what the car does. The difference is the hidden understeer / oversteer of
% the links, tabs, upright and steering (Smith, Tune to Win: "deflection
% steer"; Guiggiani 6.18 compliant steering) - and it is now a design
% quantity: stiffen the tab, choose the tube, size the upright, and the
% solver sees the balance move.
z = struct('toePerFy', 0, 'camberPerFy', 0, 'toePerFx', 0, 'camberPerFx', 0, 'toePerMz', 0);
model = getfield_or(getfield_or(car.structure, 'compliance', struct()), 'model', 'derived');
manual = @(hp) fill(getfield_or(hp, 'compliance', struct()), z);
switch lower(model)
    case 'rigid'
        cF = z; cR = z; src = 'rigid';
    case 'manual'
        cF = manual(car.geometry.hpFront); cR = manual(car.geometry.hpRear); src = 'manual';
    otherwise
        d = getfield_or(car, 'derived', struct());
        if isfield(d, 'complianceFront') && isfield(d, 'complianceRear')
            cF = fill(d.complianceFront, z); cR = fill(d.complianceRear, z); src = 'derived';
        else
            cF = manual(car.geometry.hpFront); cR = manual(car.geometry.hpRear); src = 'manual (not derived yet - call carDerive)';
        end
end
end

function c = fill(c, z)
fn = fieldnames(z);
for k = 1:numel(fn)
    if ~isfield(c, fn{k}) || isempty(c.(fn{k})) || ~isfinite(c.(fn{k})), c.(fn{k}) = z.(fn{k}); end
end
end
