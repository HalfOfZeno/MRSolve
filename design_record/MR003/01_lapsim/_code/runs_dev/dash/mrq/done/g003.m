R = pwd; B = fullfile(R,'runs','_dev','dash','backup');
s = fileread(fullfile(R,'solveline','solvelineStages.m'));
i = strfind(s, ['''stageSensitivities'', 5' newline '             ''aeroPackage'''])
j = strfind(s, ['''stageIntakeExhaust'', 16}];']);
s0 = [s(1:i-1) '''stageSensitivities'', 5}];' s(j+numel('''stageIntakeExhaust'', 16}];'):end)];
fid = fopen(fullfile(B,'solvelineStages.m.bak'),'w'); fwrite(fid,s0); fclose(fid);
disp(dir(B))
[~,o] = system('findstr /n /i geometryFile solveline\stages\stageAeroPackage.m'); disp(o)
[~,o] = system('git diff --stat -- solveline/solvelineStages.m'); disp(o)
