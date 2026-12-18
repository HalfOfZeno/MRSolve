[s1_, ~] = system('start "MRQMASS" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mrq\launch_mrq_mass.bat"');
[s2_, ~] = system('start "MRQMEX" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mex\launch_mrq_mex.bat"');
fprintf('launch mass %d, mex %d\n', s1_, s2_);
if ~isfolder('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack'), mkdir('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack'); end
d = dir(fullfile('C:\Users\yoges\Documents\FSAE_SimSuite', '**', '*trengthScreen*.m')); for k = 1:numel(d), fprintf('%s\n', fullfile(d(k).folder, d(k).name)); end
d = dir(fullfile('C:\Users\yoges\Documents\FSAE_SimSuite', 'cad', '*')); fprintf('cad: %s\n', strjoin({d(~[d.isdir]).name}, ', '));
d = dir(fullfile('C:\Users\yoges\Documents\FSAE_SimSuite', 'runs', '_dev', 'frame2', '*capsule*')); fprintf('capsule files: %s\n', strjoin({d.name}, ', '));
