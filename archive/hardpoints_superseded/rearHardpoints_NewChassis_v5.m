function hp = rearHardpoints_NewChassis_v5()
%REARHARDPOINTS_NEWCHASSIS_V5 ROUND-9f WINNING rear hardpoints (2026-09-28): rigidly re-translated from v4 to WB1530/trackF1250/trackR1200mm (kinematically exact, core/translateHardpointsRigid.m) - internal linkage geometry unchanged, only the corner's position moved. Static camber -1.5deg (roll-compensation-derived, see front header). Anti-squat 22.3%% (target 15-25%%), packaging +10.3mm (fine grid), rules-gate PASS. Supersedes v4.
hp = struct();
hp.side = 'L';
hp.corner = 'rear';

hp.upper.ballJoint0 = [1580.6708 510.06032 289.05245];
hp.upper.axisPoint  = [1467.3999 345.83486 243.91147];
hp.upper.axisDir    = [0.99979718 0 -0.02013946];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [1557.8862 542.76632 130.42335];
hp.lower.axisPoint  = [1467.281 202.59127 112.51068];
hp.lower.axisDir    = [0.99777639 0 -0.066650428];
hp.lower.legSpread  = 300;
hp.lower.legPoints  = [1390 250 120;1690 250 120];

hp.tie.outer0      = [1599.8672 554.40705 153.23561];
hp.tie.inner0      = [1743.7715 247.0409 100.68393];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [1570 600 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = -1.5;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [1426.436 448.14983 120.9131];

hp.bellcrank.pivot            = [1622.2613 332.8877 266.80231];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [1678.0066 479.57826 350.72043];
hp.bellcrank.damperArmPoint0  = [1703.4353 475.62366 253.0453];

hp.damper.chassisPoint = [1619.1466 368.46676 526.32243];

hp.driveshaft.inboardPoint = [1540 60 120];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
