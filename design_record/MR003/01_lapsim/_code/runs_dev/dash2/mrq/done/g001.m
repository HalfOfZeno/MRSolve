% g001: the demo build = runs\_dev\dash2\go_01.m (20 Nov 2026, lead's go; nothing installed into the repo)
try, eval(fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash2\go_01.m')); catch gE, fprintf('g001 ERROR: %s\n', getReport(gE, 'extended', 'hyperlinks', 'off')); end
mrqStop = true;
