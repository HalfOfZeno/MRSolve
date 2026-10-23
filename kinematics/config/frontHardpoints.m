function hp = frontHardpoints()
%FRONTHARDPOINTS Round-9g v6 winner (was frontHardpoints_NewChassis_v6). Round-9g WINNER front hardpoints for WB=1535/trackF=1220/trackR=1180 (2026-09-28, CORRECTED: the team confirmed these are the real fixed chassis dimensions, superseding Round 9f's mistaken re-derivation to 1530/1250/1200). Carries every OTHER Round 9f derivation (ride-frequency spring rates, front ARB, roll-compensated static camber, IN.11.2.2 CG-height ceiling, mass reconciliation) recomputed against the correct 1220mm front / 1180mm rear track. Rules gate PASS (7/7), front roll share 56.00% (target 54-58%), anti-dive 26.83% (target 20-30%), packaging clearance +10.31mm (pushrod), SIS keep-out +0.72mm.
hp = struct();
hp.side = 'L';
hp.corner = 'front';

hp.upper.ballJoint0 = [-7.0914164 535.44781 235.29347];
hp.upper.axisPoint  = [122.023 369.70037 193.31787];
hp.upper.axisDir    = [0.99884964 0 -0.047952022];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [-8.5372945 556.01036 144.41274];
hp.lower.axisPoint  = [226.5726 293.27536 113.0145];
hp.lower.axisDir    = [0.99999524 0 -0.0030846256];
hp.lower.legSpread  = 70;

hp.tie.outer0      = [184.718 415.42084 246.9249];
hp.tie.inner0      = [49.275374 261.55939 349.15711];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [40 610 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = -1.5;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [-187.29939 521.21239 147.43835];

hp.bellcrank.pivot            = [182.45344 423.84402 246.55887];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [397.87194 577.2877 314.72633];
hp.bellcrank.damperArmPoint0  = [201.02618 450.74297 406.98403];

hp.damper.chassisPoint = [75.550242 272.64756 442.07371];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
