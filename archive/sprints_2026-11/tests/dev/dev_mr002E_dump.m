% dev_mr002E_dump: writes the MR002E (rev D variant b) hardpoints as plain text, left corners (+Y), car frame mm: X rearward from the front axle line, Y left, Z up.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
Bb = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_b.mat')); car = carMR002(); Bo = car.geometry.hpRear;
fid = fopen(fullfile(root, 'reports', 'MR002_revD', 'MR002E_hardpoints.txt'), 'w');
w = @(n, v) fprintf(fid, '%-34s %10.3f %10.3f %10.3f\n', n, v(1), v(2), v(3));
fprintf(fid, 'MR002E suspension hardpoints (mm). Car frame: origin on the front axle line at ground, X rearward, Y left (+Y corner listed; right side mirrors), Z up.\nFront = MR002 original geometry (frozen); rear = MR002E (rev D variant b: leaned main hoop, tab allowance 8..25 mm).\n\n');
for sec = 1:3
    switch sec, case 1, hp = car.geometry.hpFront; t = 'FRONT corner'; case 2, hp = Bb.hpRear; t = 'REAR corner  (MR002E)'; case 3, hp = Bo; t = 'REAR corner  (MR002 original, for comparison)'; end
    fprintf(fid, '== %s ==\n', t);
    w('upper wishbone front-leg chassis', hp.upper.legPoints(1, :)); w('upper wishbone rear-leg chassis', hp.upper.legPoints(2, :)); w('upper ball joint (UBJ)', hp.upper.ballJoint0);
    w('lower wishbone front-leg chassis', hp.lower.legPoints(1, :)); w('lower wishbone rear-leg chassis', hp.lower.legPoints(2, :)); w('lower ball joint (LBJ)', hp.lower.ballJoint0);
    w('tie rod inner (TRI)', hp.tie.inner0); w('tie rod outer (TRO)', hp.tie.outer0); w('wheel centre', hp.wheel.center0);
    fprintf(fid, '%-34s %10.3f   static camber %.3f deg\n', 'wheel static radius', hp.wheel.staticRadius, hp.wheel.staticCamber0);
    if isfield(hp, 'bellcrank') && isstruct(hp.bellcrank), w('rocker pivot', hp.bellcrank.pivot); w('rocker pushrod arm point', hp.bellcrank.pushrodArmPoint0); w('rocker damper arm point', hp.bellcrank.damperArmPoint0); w('rocker axis dir', hp.bellcrank.axisDir); end
    if isfield(hp, 'damper') && isstruct(hp.damper) && isfield(hp.damper, 'chassisPoint'), w('damper chassis point', hp.damper.chassisPoint); end
    if isfield(hp, 'pushrod') && isstruct(hp.pushrod) && isfield(hp.pushrod, 'inboardOnArm'), fprintf(fid, '%-34s attached to %s, inboard on arm: %s\n', 'pushrod', char(string(hp.pushrod.attachedTo)), mat2str(hp.pushrod.inboardOnArm, 4)); end
    if isfield(hp, 'driveshaft') && isstruct(hp.driveshaft) && isfield(hp.driveshaft, 'inboardPoint'), w('half-shaft inboard point', hp.driveshaft.inboardPoint); end
    fprintf(fid, '\n');
end
fclose(fid); disp('dump ok');
