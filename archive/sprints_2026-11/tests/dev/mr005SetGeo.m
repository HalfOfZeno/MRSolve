function c = mr005SetGeo(c, hf, hr)
%MR005SETGEO Put a front / rear corner solve on a car (4 Nov 2026; a function file so parfor workers can call it).
c.geometry.hpFront = hf; c.geometry.hpRear = hr;
c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
