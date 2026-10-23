function hp = frontHardpoints_NewChassis_v2()
%FRONTHARDPOINTS_NEWCHASSIS_V2 Round-9c fastCornerOptimize output for WB=1535/trackF=1220/trackR=1180 (2026-09-27), packaging-clearance-checked and design-quality-polished. Supersedes v1 (which had a severe unchecked tyre/pushrod interference). See project doc Round 9c.
hp = struct();
hp.side = 'L';
hp.corner = 'front';

hp.upper.ballJoint0 = [-3.4968372 530.90179 243.9771];
hp.upper.axisPoint  = [106.212 369.14561 188.26044];
hp.upper.axisDir    = [1 0 0];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [-4.0438397 548.88718 159.56496];
hp.lower.axisPoint  = [216.37315 298.52654 108.83848];
hp.lower.axisDir    = [1 0 0];
hp.lower.legSpread  = 70;

hp.tie.outer0      = [179.22805 421.619 243.71116];
hp.tie.inner0      = [46.437119 263.55975 350.53969];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [40 610 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [-190.11057 506.51752 146.1937];

hp.bellcrank.pivot            = [189.00412 412.14459 266.42687];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [394.87967 585.82481 307.49536];
hp.bellcrank.damperArmPoint0  = [196.02179 469.6481 395.21662];

hp.damper.chassisPoint = [74.710861 262.71704 444.61506];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
