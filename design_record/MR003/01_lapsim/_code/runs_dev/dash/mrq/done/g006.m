[~,o] = system('git status --short -- app solveline viz data'); disp(o)
[~,o] = system('git diff --stat -- app/MRSolve.m solveline/stageViews.m solveline/solvelineStages.m'); disp(o)
[~,o] = system('git diff -U0 -- app/MRSolve.m solveline/stageViews.m solveline/solvelineStages.m'); disp(o)
