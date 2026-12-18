R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); MH = fullfile(R0, 'runs', '_dev', 'mhb'); addpath(MH, '-begin');
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62;
disp(fieldnames(r62)'); Ms = r62.Ms; disp(fieldnames(Ms)');
disp(Ms.members(:, :)); disp(Ms.tubes); disp(Ms.nodes);
disp(fieldnames(r62.o)'); disp(fieldnames(r62.o.Q)'); disp(fieldnames(r62.R)'); disp(r62.R.K); disp(r62.Rn.K);
disp(fieldnames(r62.I)');
fprintf('which: %s | %s | %s | %s | %s\n', which('bfeR3Solve'), which('r6Size2'), which('bfeStrength'), which('bfeStrengthScreen'), which('bfeSolveStatic'));
w = whos('-file', fullfile(F2, 'r6_inputs.mat')); fprintf('r6_inputs: %s\n', strjoin({w.name}, ' '));
w = whos('-file', fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'r6p2_export_inputs.mat')); fprintf('export_inputs: %s\n', strjoin({w.name}, ' '));
try, disp(Ms.loads); catch, end
try, disp(Ms.centreNames); catch, end
ver_ = ver; fprintf('%s; ', ver_.Name); fprintf('\n');
jr = fullfile(matlabroot, 'java', 'jarext'); d = dir(fullfile(jr, '*pdf*')); disp({d.name}); d = dir(fullfile(jr, '**', '*pdfbox*')); disp({d.name});
[st, ou] = system('where python'); disp(ou); [st, ou] = system('where pdftotext'); disp(ou);
