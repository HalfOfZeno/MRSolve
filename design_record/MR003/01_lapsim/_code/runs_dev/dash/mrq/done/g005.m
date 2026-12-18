D = fullfile(pwd,'runs','_dev','dash'); addpath(fullfile(D,'test')); rehash;
S = RunStore(fullfile(D,'root'));
app = MRSolve(S, '', '', struct('visible', false)); %#ok<NASGU>
disp(class(app)); disp(app.runA)
tmp = fullfile(D,'snapshots','_m'); files = dashSnapshots(app, tmp);
dst = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\dash'; if ~isfolder(dst), mkdir(dst); end
for k = 1:numel(files)
  [~,n,e] = fileparts(files{k}); g = fullfile(D,'snapshots',['merged_' n e]);
  copyfile(files{k}, g); copyfile(g, dst); disp(g)
end
delete(app); rmdir(tmp,'s');
