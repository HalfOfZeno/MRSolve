R = pwd; D = fullfile(R,'runs','_dev','dash'); disp(R)
mp = {'stage','solveline\stages'; 'view','solveline\views'; 'page','app\pages'; 'viz','viz\app'};
cp = {'stageIntakeExhaust.m','solveline\stages'; 'stageAeroPackage.m','solveline\stages'
 'viewIntakeExhaust.m','solveline\views'; 'viewAeroPackage.m','solveline\views'
 'pageIntakeExhaust.m','app\pages'; 'pageAero.m','app\pages'
 'vizIeLayout.m','viz\app'; 'vizIeMargins.m','viz\app'; 'vizAeroMap.m','viz\app'; 'vizAeroConfigs.m','viz\app'; 'vizAeroSide.m','viz\app'
 'MR003_aero_geometry_revA.csv','data\car\MR003'};
bad = 0;
for k = 1:size(cp,1)
  s = fullfile(D,'code',cp{k,1}); t = fullfile(R,cp{k,2},cp{k,1});
  fprintf('%s -> exists_dir=%d exists_file=%d\n', cp{k,1}, isfolder(fullfile(R,cp{k,2})), isfile(t));
  if isfile(t), bad = bad+1; end
end
for f = {'app\MRSolve.m','solveline\stageViews.m','solveline\solvelineStages.m'}
  fprintf('%s crlf=%d\n', f{1}, contains(fileread(fullfile(R,f{1})), char([13 10])));
end
[~,o] = system('git status --short'); disp(o)
fprintf('BAD=%d\n', bad);
