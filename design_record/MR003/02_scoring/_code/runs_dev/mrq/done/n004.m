% n004: n003 again with the installer run by eval (its folder is not on the path before it runs)
nvS = fileread(fullfile(R0, 'runs', '_dev', 'mrq', 'done', 'n003.m')); nvS = strrep(nvS, 'nvInstall;', 'eval(fileread(fullfile(NV, ''nvInstall.m'')));'); eval(nvS);
