R = pwd; D = fullfile(R,'runs','_dev','dash'); B = fullfile(D,'backup'); if ~isfolder(B), mkdir(B); end
cp = {'stageIntakeExhaust.m','solveline\stages'; 'stageAeroPackage.m','solveline\stages'
 'viewIntakeExhaust.m','solveline\views'; 'viewAeroPackage.m','solveline\views'
 'pageIntakeExhaust.m','app\pages'; 'pageAero.m','app\pages'
 'vizIeLayout.m','viz\app'; 'vizIeMargins.m','viz\app'; 'vizAeroMap.m','viz\app'; 'vizAeroConfigs.m','viz\app'; 'vizAeroSide.m','viz\app'
 'MR003_aero_geometry_revA.csv','data\car\MR003'};
for k = 1:size(cp,1)
  [ok,msg] = copyfile(fullfile(D,'code',cp{k,1}), fullfile(R,cp{k,2},cp{k,1})); fprintf('copy %s ok=%d %s\n', cp{k,1}, ok, msg);
end
% patches
P = struct('f',{},'a',{},'b',{});
P(1).f = 'app\MRSolve.m';
P(1).a = {'''Mass'', ''Aero'', ''Lap'', ''Structure''', '''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'''
    '''Mass & layout'', ''Aero map'', ...', '''Mass & layout'', ''Aero map'', ''Intake & exhaust'', ...'
    '{''M1'', ''M2'', ''M3'', ''M6'', ''M5'', ''M6'', ''M1'',', '{''M1'', ''M2'', ''M3'', ''M6'', ''M5'', ''M6'', ''M6'', ''M1'','
    'IMPLEMENTED = {''Runs'', ''Mass'', ''Lap'', ''Robustness''}', 'IMPLEMENTED = {''Runs'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Robustness''}'};
P(2).f = 'solveline\stageViews.m';
P(2).a = {'''sensitivities'', {{@viewSensitivities, 1}});   % 16 Nov 2026: the dP/dx tornado (Robustness page tab)', ...
  ['''sensitivities'', {{@viewSensitivities, 1}}, ...   % 16 Nov 2026: the dP/dx tornado (Robustness page tab)' newline ...
   '    ''aeroPackage'', {{@viewAeroPackage, 1}}, ...        % 18 Nov 2026: map family, scored configurations, side sketch (Aero map page)' newline ...
   '    ''intakeExhaust'', {{@viewIntakeExhaust, 1}});       % 18 Nov 2026: capsules vs frame and rules (Intake & exhaust page)']};
P(3).f = 'solveline\solvelineStages.m';
P(3).a = {'''sensitivities'',  ''Sensitivities dP/dx'',              ''E'',    ''stageSensitivities'', 5}};', ...
  ['''sensitivities'',  ''Sensitivities dP/dx'',              ''E'',    ''stageSensitivities'', 5' newline ...
   '             ''aeroPackage'',   ''Aero package (map family, scored configurations)'', ''E'', ''stageAeroPackage'', 16' newline ...
   '             ''intakeExhaust'', ''Intake + exhaust intent (capsules vs frame, rules)'', ''E'', ''stageIntakeExhaust'', 16}];']};
for p = 1:3
  f = fullfile(R, P(p).f); [~,n] = fileparts(f); s = fileread(f);
  A = P(p).a; if size(A,1)==1 && size(A,2)==2, else, end
  ok = true; for k = 1:size(A,1), if numel(strfind(s, A{k,1})) ~= 1, ok = false; fprintf('NOMATCH %s row %d\n', P(p).f, k); end, end
  if ~ok, error('patch context mismatch'); end
  copyfile(f, fullfile(B, [n '.m.bak']));
  for k = 1:size(A,1), s = strrep(s, A{k,1}, A{k,2}); end
  fid = fopen(f,'w'); fwrite(fid, s); fclose(fid); fprintf('patched %s\n', P(p).f);
end
[~,o] = system('findstr /n /i geometryFile solveline\stages\stageAeroPackage.m'); disp(o)
