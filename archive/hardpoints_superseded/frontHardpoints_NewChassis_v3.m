function hp = frontHardpoints_NewChassis_v3()
%FRONTHARDPOINTS_NEWCHASSIS_V3 Round-9d WINNING front hardpoints for WB=1535/trackF=1220/trackR=1180 (2026-09-27): packaging-verified at 15x9 grid (+10.2mm), rules-gate PASS, anti-dive 26.3%% (target 20-30%%), front roll share 49.2%% (LTS target 50-55%%). hp.upper/lower.axisDir are NO LONGER parallel to X - see project doc Round 9d.
hp = struct();
hp.side = 'L';
hp.corner = 'front';

hp.upper.ballJoint0 = [-0.30730088 533.50845 230.50959];
hp.upper.axisPoint  = [120.60053 371.57405 193.66];
hp.upper.axisDir    = [0.99888288 0 -0.047254585];
hp.upper.legSpread  = 70;

hp.lower.ballJoint0 = [-2.1949967 549.21403 141.84838];
hp.lower.axisPoint  = [221.6996 297.77816 113.40677];
hp.lower.axisDir    = [1 0 -1.0939862e-06];
hp.lower.legSpread  = 70;

hp.tie.outer0      = [180.93897 421.28229 254.23684];
hp.tie.inner0      = [46.754426 267.63362 350.07866];
hp.tie.rackAxisDir = [0 1 0];

hp.wheel.center0       = [40 610 228.6];
hp.wheel.staticRadius  = 228.6;
hp.wheel.width         = 190;
hp.wheel.staticCamber0 = 0;
hp.wheel.rimRadius     = 127;

hp.pushrod.attachedTo   = 'lower';
hp.pushrod.inboardOnArm = [-188.91435 519.83833 155.12603];

hp.bellcrank.pivot            = [185.09574 412.33418 259.34269];
hp.bellcrank.axisDir          = [1 0 0];
hp.bellcrank.pushrodArmPoint0 = [397.45965 582.46941 312.18791];
hp.bellcrank.damperArmPoint0  = [195.56974 462.17539 404.52769];

hp.damper.chassisPoint = [78.461426 266.06755 446.3757];

hp.compliance.toePerFy    = 0;
hp.compliance.camberPerFy = 0;
hp.compliance.toePerMz    = 0;
end
