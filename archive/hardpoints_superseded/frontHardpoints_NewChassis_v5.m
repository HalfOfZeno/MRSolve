function hp = frontHardpoints_NewChassis_v5()
%FRONTHARDPOINTS_NEWCHASSIS_V5 ROUND-9f WINNING front hardpoints (2026-09-28): first candidate where every top-level vehicle parameter (wheelbase 1530mm, trackF 1250/trackR 1200mm, CG 260mm, weight dist 46%% front, brake bias 65%% front, spring rates 150/300 lb/in Ohlins, front ARB 130.6 Nm/deg, static camber -1.5deg) was independently derived (FSAE_LTS lap-time sweeps, IN.11.2.2 tilt-test rollover math, ride-frequency spring sizing, roll-compensated camber targeting) rather than assumed or carried over. Packaging-verified 15x9 (+10.3mm pushrod), rules-gate PASS (SIS clearance +0.72mm - still thin, placeholder chassis envelope). Anti-dive 26.7%% (target 20-30%%), front roll share 56.0%% (target 54-58%%, LTS-verified at THIS chassis's own dims). Supersedes v4.
hp = struct();
hp.side = 'L';
hp.corner = 'front';

hp.upper.ballJoint0 = [-7.0914164 550.44781 235.29347];
hp.upper.axisPoint  = [122.023 384.70037 193.31787];
hp.upper.axisDir    = [0.99884964 0 -0.047952022];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [-8.5372945 571.01036 144.41274];
hp.lower.axisPoint  = [226.5726 308.27536 113.0145];
hp.lower.axisDir    = [0.99999524 0 -0.0030846256];
hp.lower.legSpread  = 70;

hp.tie.outer0      = [184.718 430.42084 246.9249];
hp.tie.inner0      = [49.275374 276.55939 349.15711];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [40 625 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = -1.5;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [-187.29939 536.21239 147.43835];

hp.bellcrank.pivot            = [182.45344 438.84402 246.55887];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [397.87194 592.2877 314.72633];
hp.bellcrank.damperArmPoint0  = [201.02618 465.74297 406.98403];

hp.damper.chassisPoint = [75.550242 287.64756 442.07371];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
