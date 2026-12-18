[st_, ou_] = system('start "MRQMEX" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mex\launch_mrq_mex.bat"'); fprintf('launch of the MEX-audit MATLAB instance: status %d %s\n', st_, strtrim(ou_));
[~, tl_] = system('tasklist /FI "IMAGENAME eq MATLAB.exe" /FO CSV /NH'); disp(tl_);
