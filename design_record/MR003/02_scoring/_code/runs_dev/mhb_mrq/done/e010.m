% e010 (task 1): fix the empty-loop in mhbTabs63b.m line 57 (unique of an empty list is 0x1, which a for loop runs once) and run again
S10 = struct(); S10.f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabs63b.m'; S10.src = fileread(S10.f);
S10.a = 'for ej = unique([PL([PL.td] > 0).e]),'; S10.b = 'for ej = reshape(unique([PL([PL.td] > 0).e]), 1, []),'; fprintf('hits %d\n', numel(strfind(S10.src, S10.a))); S10.src = strrep(S10.src, S10.a, S10.b);
fid = fopen(S10.f, 'w'); fwrite(fid, S10.src); fclose(fid); clear S8
try, run(S10.f); catch err, fprintf('ERROR %s\n', err.message); for k = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(k).name, err.stack(k).line); end, end
