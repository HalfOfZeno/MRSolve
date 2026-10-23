function pCur = uprightTransformPoint(pLocal0, UBJ0, UBJcur, Rbase, curAxis, thetaSpinDeg)
%UPRIGHTTRANSFORMPOINT Map a reference-pose point that is rigidly attached
%   to the upright (e.g. tie-rod outer, wheel centre, an upright-mounted
%   pushrod pickup) to its current position, given the solved current
%   kingpin endpoints (UBJcur/LBJcur, via Rbase/curAxis) and free spin angle
%   about the kingpin axis.
Rspin = rodriguesMatrix(curAxis, thetaSpinDeg);
rel0 = pLocal0(:)' - UBJ0(:)';
pCur = UBJcur(:)' + (Rspin * Rbase * rel0')';
end
