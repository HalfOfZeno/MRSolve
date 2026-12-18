% e043: e042 again (rmfield fix: allNodes has PT only); V2 hot-end locations; takes the shadow aeroMountLoads off the path at the end in every case
t = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mrq\done\e042.m'); t = strrep(t, 'M.allNodes = rmfield(M.allNodes, {''PT'', ''PT_''});', 'M.allNodes = rmfield(M.allNodes, intersect(fieldnames(M.allNodes), {''PT'', ''PT_''}));'); t = strrep(t, 'for v = 1:2', 'for v = 2');
try, eval(t); catch err, fprintf('ERROR %s\n', err.message); end
rmpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\amr'); rehash path; fprintf('aeroMountLoads now: %s\n', which('aeroMountLoads'));
