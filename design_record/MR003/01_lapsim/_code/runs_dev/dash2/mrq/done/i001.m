% i001: install = runs\_dev\dash2\install_01.m (20 Nov 2026; waits for the mhb queue to be idle; restores the backups on any failure)
try, eval(fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash2\install_01.m')); catch iE, fprintf('i001 ERROR: %s\n', getReport(iE, 'extended', 'hyperlinks', 'off')); end
mrqStop = true;
