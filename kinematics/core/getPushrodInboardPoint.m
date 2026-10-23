function p = getPushrodInboardPoint(hp, pose)
%GETPUSHRODINBOARDPOINT Current position of the pushrod's inboard/upright
%   pickup, whichever rigid body it is attached to.
switch hp.pushrod.attachedTo
    case 'upright'
        p = uprightTransformPoint(hp.pushrod.inboardOnArm, hp.upper.ballJoint0, pose.UBJ, pose.Rbase, pose.kingpinDir, pose.thetaSpin);
    case 'lower'
        p = rotatePointAboutAxis(hp.pushrod.inboardOnArm, hp.lower.axisPoint, hp.lower.axisDir, pose.thetaL);
    case 'upper'
        p = rotatePointAboutAxis(hp.pushrod.inboardOnArm, hp.upper.axisPoint, hp.upper.axisDir, pose.thetaU);
    otherwise
        error('getPushrodInboardPoint:badAttachment', 'Unknown pushrod attachment "%s"', hp.pushrod.attachedTo);
end
end
