function hpOut = perturbHardpointField(hp, fieldPath, axisIdx, deltaMm)
%PERTURBHARDPOINTFIELD Return a COPY of hp with one coordinate of one named
%   point shifted by deltaMm. fieldPath is a dot-separated string naming a
%   1x3 point field, e.g. 'upper.ballJoint0' or 'tie.inner0'. axisIdx is
%   1=X, 2=Y, 3=Z. Used by computeHardpointSensitivity.m to build finite-
%   difference perturbations without hand-writing a case for every point.
hpOut = hp;
parts = strsplit(fieldPath, '.');
pt = hpOut.(parts{1}).(parts{2});
pt(axisIdx) = pt(axisIdx) + deltaMm;
hpOut.(parts{1}).(parts{2}) = pt;
end
