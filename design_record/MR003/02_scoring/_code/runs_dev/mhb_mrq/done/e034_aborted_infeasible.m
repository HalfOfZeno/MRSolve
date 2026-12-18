% e034 (front actuation A): PUSHROD re-solve F05A on r6.3b with the new rows, seeded from F04G
clear PR_PULL H11_HPF H11_HPR; Z34 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\hp_F04G_R05B.mat'); H11_HPR = Z34.hpRear;
PR_PULL = false; PR_HP0 = Z34.hpFront; LABEL = 'F05A'; cd('C:\Users\yoges\Documents\FSAE_SimSuite');
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_solve.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
