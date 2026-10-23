function writeHpConfig(hp, funcName, filePath, headerNote)
%WRITEHPCONFIG Serialize a hardpoint struct to a config-style .m function file.
%   Written 2026-09-27 (Round 9) to export fastCornerOptimize.m results
%   for the new chassis (wheelbase=1535, trackF=1220, trackR=1180) without
%   manual transcription of numeric values.
fid = fopen(filePath, 'w');
fprintf(fid, 'function hp = %s()\n', funcName);
fprintf(fid, '%%%s %s\n', upper(funcName), headerNote);
fprintf(fid, 'hp = struct();\n');
fprintf(fid, 'hp.side = ''%s'';\n', hp.side);
fprintf(fid, 'hp.corner = ''%s'';\n\n', hp.corner);

fprintf(fid, 'hp.upper.ballJoint0 = %s;\n', mat2str(hp.upper.ballJoint0, 8));
fprintf(fid, 'hp.upper.axisPoint  = %s;\n', mat2str(hp.upper.axisPoint, 8));
fprintf(fid, 'hp.upper.axisDir    = %s;\n', mat2str(hp.upper.axisDir, 8));
fprintf(fid, 'hp.upper.legSpread  = %s;\n\n', mat2str(hp.upper.legSpread, 8));

fprintf(fid, 'hp.lower.ballJoint0 = %s;\n', mat2str(hp.lower.ballJoint0, 8));
fprintf(fid, 'hp.lower.axisPoint  = %s;\n', mat2str(hp.lower.axisPoint, 8));
fprintf(fid, 'hp.lower.axisDir    = %s;\n', mat2str(hp.lower.axisDir, 8));
fprintf(fid, 'hp.lower.legSpread  = %s;\n', mat2str(hp.lower.legSpread, 8));
if isfield(hp.lower, 'legPoints')
    fprintf(fid, 'hp.lower.legPoints  = %s;\n', mat2str(hp.lower.legPoints, 8));
end
fprintf(fid, '\n');

fprintf(fid, 'hp.tie.outer0      = %s;\n', mat2str(hp.tie.outer0, 8));
fprintf(fid, 'hp.tie.inner0      = %s;\n', mat2str(hp.tie.inner0, 8));
fprintf(fid, 'hp.tie.rackAxisDir = %s;\n\n', mat2str(hp.tie.rackAxisDir, 8));

fprintf(fid, 'hp.wheel.center0       = %s;\n', mat2str(hp.wheel.center0, 8));
fprintf(fid, 'hp.wheel.staticRadius  = %s;\n', mat2str(hp.wheel.staticRadius, 8));
fprintf(fid, 'hp.wheel.width         = %s;\n', mat2str(hp.wheel.width, 8));
fprintf(fid, 'hp.wheel.staticCamber0 = %s;\n', mat2str(hp.wheel.staticCamber0, 8));
fprintf(fid, 'hp.wheel.rimRadius     = %s;\n\n', mat2str(hp.wheel.rimRadius, 8));

fprintf(fid, 'hp.pushrod.attachedTo   = ''%s'';\n', hp.pushrod.attachedTo);
fprintf(fid, 'hp.pushrod.inboardOnArm = %s;\n\n', mat2str(hp.pushrod.inboardOnArm, 8));

fprintf(fid, 'hp.bellcrank.pivot            = %s;\n', mat2str(hp.bellcrank.pivot, 8));
fprintf(fid, 'hp.bellcrank.axisDir          = %s;\n', mat2str(hp.bellcrank.axisDir, 8));
fprintf(fid, 'hp.bellcrank.pushrodArmPoint0 = %s;\n', mat2str(hp.bellcrank.pushrodArmPoint0, 8));
fprintf(fid, 'hp.bellcrank.damperArmPoint0  = %s;\n\n', mat2str(hp.bellcrank.damperArmPoint0, 8));

fprintf(fid, 'hp.damper.chassisPoint = %s;\n\n', mat2str(hp.damper.chassisPoint, 8));

if isfield(hp, 'driveshaft')
    fprintf(fid, 'hp.driveshaft.inboardPoint = %s;\n\n', mat2str(hp.driveshaft.inboardPoint, 8));
end

fprintf(fid, 'hp.compliance.toePerFy    = %s;\n', mat2str(hp.compliance.toePerFy, 8));
fprintf(fid, 'hp.compliance.camberPerFy = %s;\n', mat2str(hp.compliance.camberPerFy, 8));
fprintf(fid, 'hp.compliance.toePerMz    = %s;\n', mat2str(hp.compliance.toePerMz, 8));
fprintf(fid, 'end\n');
fclose(fid);
end
