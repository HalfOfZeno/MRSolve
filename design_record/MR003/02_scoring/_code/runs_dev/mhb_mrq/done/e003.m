% e003: how are the ENG / LNK sections defined
S3 = struct(); S3.L = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mhb_r6p3b_light1.mat', 'Mb', 'E0'); tb = S3.L.Mb.tubes; disp(tb); f = fieldnames(tb);
for k = 1:numel(f), v = tb.(f{k}); if isstruct(v), fprintf('%s: %s\n', f{k}, jsonencode(v)); else, fprintf('%s: %s\n', f{k}, mat2str(v)); end, end
Q = S3.L.E0.Q; e = find(Q.R.isEngine, 1); fprintf('engine el %s A %.4g I %.4g D %.4g t %.4g\n', Q.lab{e}, Q.R.A(e), Q.R.I(e), Q.R.D(e), Q.R.t(e));
e = find(strcmp(Q.lab, 'DHa-EC') | strcmp(Q.lab, 'DHa-EC'), 1); if ~isempty(e), fprintf('DHa-EC A %.4g I %.4g D %.4g t %.4g\n', Q.R.A(e), Q.R.I(e), Q.R.D(e), Q.R.t(e)); end
fprintf('labels with E: %s\n', strjoin(Q.lab(contains(Q.lab, {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb'})), ' '));
t = fileread(which('bfeBuild')); i = strfind(t, 'ENG'); for k = i(1:min(4, end)), fprintf('bfeBuild: ...%s...\n', t(max(1, k - 200):min(end, k + 200))); end
t = fileread(which('bfeStrength')); i = strfind(t, 'isEngine'); for k = i(1:min(3, end)), fprintf('bfeStrength: ...%s...\n', t(max(1, k - 250):min(end, k + 250))); end
