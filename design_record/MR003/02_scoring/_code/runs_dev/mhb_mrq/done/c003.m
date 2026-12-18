% c003: FE member table of the recommended lap belt fix C3, to CSV; then stop the queue
W = resW{3}; Q = W.Q; gt = Q.gtable; mE = max(W.uE, [], 2); mT = max(W.uT, [], 2); fn = fullfile(MH, 'r6p3_C3_fe_members.csv'); fid = fopen(fn, 'w');
fprintf(fid, 'member,tube,L_mm,end_util,U_STATIC,status,hot_ends,U_BUCKLING,belt19p5_node,belt19p5_gusset,belt19p5_buckling_SF1\n');
for j = 1:height(gt), fprintf(fid, '%s,%s,%d,%.4f,%.4f,%s,%d,%.4f,%.3f,%.3f,%.3f\n', gt.member{j}, gt.tube{j}, gt.L(j), gt.util(j), gt.utilG(j), gt.status{j}, gt.hotEnds(j), W.buck(j), 1.5 * mE(j), 1.5 * mT(j), 1.5 * max(W.bu(j, :))); end
fclose(fid); d = dir(fn); fprintf('%s %d bytes, %d rows\n', fn, d.bytes, height(gt)); mrqStop = true;
