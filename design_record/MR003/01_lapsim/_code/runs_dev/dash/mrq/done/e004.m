d = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\dash';
if ~isfolder(d), mkdir(d); end
fl = dir(fullfile(pwd,'runs','_dev','dash','snapshots','*.png'));
for i=1:numel(fl), [ok,m] = copyfile(fullfile(fl(i).folder, fl(i).name), d); fprintf('%s %d %s\n', fl(i).name, ok, m); end
disp(dir(d));
