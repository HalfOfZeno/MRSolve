% e009 (task 1): e008 with three fixes (struct array in struct(), a stray max over structs, a string product), written as a script file so errors show a line number, then run
S9 = struct(); S9.src = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mrq\done\e008.m');
S9.rep = {'Lmx = max([PL([PL.e] == ej).g]); ', ''; '''PL'', PL, ''U''', '''PL'', {PL}, ''U'''; 'char("r6.3" * (r.orient == 1) + "r6.2" * (r.orient == 2))', 'ORN{r.orient}'; 'ONM = {''r6.3 (bolt', 'ORN = {''r6.3'', ''r6.2''}; ONM = {''r6.3 (bolt'; '% e008 (task 1)', '% mhbTabs63b.m (shadow script, run by queue job e009) - task 1'};
for k = 1:size(S9.rep, 1), n = numel(strfind(S9.src, S9.rep{k, 1})); fprintf('replacement %d: %d hit(s)\n', k, n); S9.src = strrep(S9.src, S9.rep{k, 1}, S9.rep{k, 2}); end
S9.f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhbTabs63b.m'; fid = fopen(S9.f, 'w'); fwrite(fid, S9.src); fclose(fid);
try, run(S9.f); catch err, fprintf('ERROR %s\n', err.message); for k = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(k).name, err.stack(k).line); end, end
