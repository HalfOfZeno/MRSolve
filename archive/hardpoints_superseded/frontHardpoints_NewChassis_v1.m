function hp = frontHardpoints_NewChassis_v1()
%FRONTHARDPOINTS_NEWCHASSIS_V1 Round-9 fastCornerOptimize output for WB=1535/trackF=1220/trackR=1180 (2026-09-27). CAUTION: packaging clearance NOT checked in this fast pass - see project doc.
hp = struct();
hp.side = 'L';
hp.corner = 'front';

hp.upper.ballJoint0 = [22.651596 580 260];
hp.upper.axisPoint  = [70 340 235];
hp.upper.axisDir    = [1 0 0];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [-40 534.57668 88.476515];
hp.lower.axisPoint  = [184.52497 309.49908 96.348561];
hp.lower.axisDir    = [1 0 0];
hp.lower.legSpread  = 70;

hp.tie.outer0      = [111.01313 564.93241 288.59149];
hp.tie.inner0      = [40.831407 337.27 287.96543];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [40 610 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [74.149793 530 126.96771];

hp.bellcrank.pivot            = [210 390 329.53057];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [233.54 562.10099 303.32554];
hp.bellcrank.damperArmPoint0  = [133.54 415.36871 326.9];

hp.damper.chassisPoint = [193.00603 332.55506 482.25496];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
