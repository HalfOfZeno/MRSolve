function hp = rearHardpoints_NewChassis_v2()
%REARHARDPOINTS_NEWCHASSIS_V2 Round-9c fastCornerOptimize output for WB=1535/trackF=1220/trackR=1180 (2026-09-27), packaging-clearance-checked and design-quality-polished. Supersedes v1 (which had a severe unchecked tyre/pushrod interference). See project doc Round 9c.
hp = struct();
hp.side = 'L';
hp.corner = 'rear';

hp.upper.ballJoint0 = [1570.6741 484.03001 297.13245];
hp.upper.axisPoint  = [1482.4557 343.02456 245.71982];
hp.upper.axisDir    = [1 0 0];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [1556.5202 522.81709 124.95947];
hp.lower.axisPoint  = [1459.9635 202.09844 95.395316];
hp.lower.axisDir    = [1 0 0];
hp.lower.legSpread  = 300;
hp.lower.legPoints  = [1395 240 120;1695 240 120];

hp.tie.outer0      = [1616.065 540.88253 144.0891];
hp.tie.inner0      = [1740.5473 232.19767 109.74008];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [1575 590 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [1439.4787 429.02831 110.36735];

hp.bellcrank.pivot            = [1632.856 328.00964 259.48579];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [1676.2096 481.29597 340.63098];
hp.bellcrank.damperArmPoint0  = [1707.1933 447.35366 258.32181];

hp.damper.chassisPoint = [1609.0985 361.87224 529.67319];

hp.driveshaft.inboardPoint = [1545 60 120];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
