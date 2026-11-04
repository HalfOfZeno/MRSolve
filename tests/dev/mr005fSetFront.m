function c = mr005fSetFront(c, hf, hr)
%MR005FSETFRONT (MR005-F) put a front and a rear corner on a car (function file so parfor workers can call it)
c.geometry.hpFront = hf; c.geometry.hpRear = hr; c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1);
c = mr005fAero(c);   % the MR005-F aero target
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
