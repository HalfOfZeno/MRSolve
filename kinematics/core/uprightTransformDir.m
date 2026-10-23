function dCur = uprightTransformDir(dLocal0, Rbase, curAxis, thetaSpinDeg)
%UPRIGHTTRANSFORMDIR Rotate (no translation) a direction vector rigidly
%   attached to the upright, e.g. the wheel spin axis, for camber/toe.
Rspin = rodriguesMatrix(curAxis, thetaSpinDeg);
dCur = (Rspin * Rbase * dLocal0(:))';
dCur = dCur / norm(dCur);
end
