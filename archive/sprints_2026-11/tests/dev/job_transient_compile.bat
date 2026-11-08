@echo off
cd /d C:\Users\yoges\Documents\FSAE_SimSuite
"E:\MATLAB\R2026a\bin\matlab.exe" -batch "setup; c=applyFundamentals(mr005fAero(carMR002Eref())); if isfield(c,'derived'), c=rmfield(c,'derived'); end; t0=tic; transientCompile(c); fprintf('COMPILE DONE %.0f s\n',toc(t0))" > tests\results\transient_compile_ack.log 2>&1
