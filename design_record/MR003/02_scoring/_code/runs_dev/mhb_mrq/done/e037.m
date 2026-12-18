% e037 (front actuation A option, seed only): PUSHROD with the transmission row relaxed to 65 deg (option for the lead only), start = F04G (the e034 seed was lost with the ended instance)
clear PR_PULL H11_HPF; Z37 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\hp_F04G_R05B.mat'); H11_HPR = Z37.hpRear;
PR_PULL = false; PR_HP0 = Z37.hpFront; PR_MU = 65; PR_NEXTRA = 3; LABEL = 'F05A65'; cd('C:\Users\yoges\Documents\FSAE_SimSuite');
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
