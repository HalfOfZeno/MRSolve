function hp = rearHardpoints_NewChassis_v4()
%REARHARDPOINTS_NEWCHASSIS_V4 ROUND-9e rear hardpoints for WB=1535/trackF=1220/trackR=1180 (2026-09-27): geometry UNCHANGED from v3 (no re-optimization needed - front carried the roll-balance shift). Re-verified under updated vehicleParams.m (cgHeight 260mm, frontBrakeBias 0.65): anti-squat 22.4%% (target 15-25%%), front roll share 57.1%% consistent with front v4. Packaging/rules unaffected (unchanged geometry).
hp = struct();
hp.side = 'L';
hp.corner = 'rear';

hp.upper.ballJoint0 = [1585.6708 500.06032 289.05245];
hp.upper.axisPoint  = [1472.3999 335.83486 243.91147];
hp.upper.axisDir    = [0.99979718 0 -0.02013946];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [1562.8862 532.76632 130.42335];
hp.lower.axisPoint  = [1472.281 192.59127 112.51068];
hp.lower.axisDir    = [0.99777639 0 -0.066650428];
hp.lower.legSpread  = 300;
hp.lower.legPoints  = [1395 240 120;1695 240 120];

hp.tie.outer0      = [1604.8672 544.40705 153.23561];
hp.tie.inner0      = [1748.7715 237.0409 100.68393];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [1575 590 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [1431.436 438.14983 120.9131];

hp.bellcrank.pivot            = [1627.2613 322.8877 266.80231];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [1683.0066 469.57826 350.72043];
hp.bellcrank.damperArmPoint0  = [1708.4353 465.62366 253.0453];

hp.damper.chassisPoint = [1624.1466 358.46676 526.32243];

hp.driveshaft.inboardPoint = [1545 60 120];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
