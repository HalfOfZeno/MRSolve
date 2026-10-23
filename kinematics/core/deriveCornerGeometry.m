function d = deriveCornerGeometry(hp)
%DERIVECORNERGEOMETRY Fixed (reference-pose) link lengths derived from the
%   hardpoints - computed, never hard-coded, so the reference pose is always
%   an exact (zero-residual) solution of the loop-closure equations.
d = struct();
d.kingpinLength0 = norm(hp.upper.ballJoint0 - hp.lower.ballJoint0);
d.tieRodLength0  = norm(hp.tie.outer0 - hp.tie.inner0);
if isfield(hp, 'pushrod') && isfield(hp, 'bellcrank') && isfield(hp, 'damper')
    d.pushrodLength0 = norm(hp.pushrod.inboardOnArm - hp.bellcrank.pushrodArmPoint0);
    d.damperLength0  = norm(hp.bellcrank.damperArmPoint0 - hp.damper.chassisPoint);
end
end
