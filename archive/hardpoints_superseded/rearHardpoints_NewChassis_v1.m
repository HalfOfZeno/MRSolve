function hp = rearHardpoints_NewChassis_v1()
%REARHARDPOINTS_NEWCHASSIS_V1 Round-9 fastCornerOptimize output for WB=1535/trackF=1220/trackR=1180 (2026-09-27). CAUTION: packaging clearance NOT checked in this fast pass - see project doc.
hp = struct();
hp.side = 'L';
hp.corner = 'rear';

hp.upper.ballJoint0 = [1595 524.05025 360];
hp.upper.axisPoint  = [1464.373 310 228];
hp.upper.axisDir    = [1 0 0];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [1495 512.23105 70];
hp.lower.axisPoint  = [1445 267.2638 70];
hp.lower.axisDir    = [1 0 0];
hp.lower.legSpread  = 300;
hp.lower.legPoints  = [1395 240 120;1695 240 120];

hp.tie.outer0      = [1595 550 113.61553];
hp.tie.inner0      = [1693.9853 241.43119 110];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [1575 590 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [1468.0815 435.92592 100];

hp.bellcrank.pivot            = [1604.7064 370 310];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [1685.58 457.13 332.41471];
hp.bellcrank.damperArmPoint0  = [1685.58 439.36562 274.88873];

hp.damper.chassisPoint = [1619.1135 350 570];

hp.driveshaft.inboardPoint = [1545 60 120];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
