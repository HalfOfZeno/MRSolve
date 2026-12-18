format compact
[~, g] = system('tasklist /FI "IMAGENAME eq MATLAB.exe" /V /FO LIST'); disp(g);
try, disp(fileread(fullfile(R0,'runs','_dev','mrq','heartbeat.txt'))); catch, end
d = dir(fullfile(R0,'runs','_dev','*','heartbeat.txt')); for k=1:numel(d), fprintf('%s | %s | %s', d(k).folder, d(k).date, fileread(fullfile(d(k).folder,d(k).name))); end
d = dir(fullfile(R0,'jobs','*','*.json')); for k=1:numel(d), fprintf('%s %s %s\n', d(k).folder, d(k).name, d(k).date); end
Q = r62.o.Q;
disp('--- cases'); for k=1:14, fprintf('%2d %-7s %s | residual %.2g\n', k, Q.kind{k}, Q.cases{k}, Q.residualRel(k)); end
disp('--- Q.table'); disp(head(Q.table, 6)); disp(Q.table.Properties.VariableNames);
disp('--- Q.allow'); disp(Q.allow); disp('--- Q.info'); disp(Q.info);
disp('--- Q.R'); disp(Q.R);
disp('--- LC(1)'); disp(Q.LC(1));
disp('--- roles'); disp(unique(Q.role)'); disp(Q.lab(1:12)');
disp('--- gtable all'); disp(Q.gtable(Q.gtable.hotEnds > 0, :));
disp('--- R.members'); disp(head(r62.R.members, 6)); disp(r62.R.massByTube); disp(r62.Rn.massByTube); disp(r62.R.pickupTest); disp(r62.R.warn); disp(r62.R.info); disp(r62.R.F);
disp('--- Ms.nodes'); disp(head(r62.Ms.nodes, 5)); disp(r62.Ms.info); disp(r62.Ms.pick); disp(r62.Ms.loads); disp(r62.Ms.plates); disp(r62.Ms.hosts);
Fe = bfeBuild(r62.Me); disp('--- Fe = bfeBuild(Me)'); disp(Fe);
Fs = bfeBuild(r62.Ms); disp('--- Fs = bfeBuild(Ms)'); disp(Fs); disp(unique(Fs.cls(:))'); disp(unique(Fe.cls(:))');
E = load(fullfile(R0,'runs','_dev','cadpack','frame','r6p2_export_inputs.mat'), 'SR', 'meta'); disp(E.SR); disp(E.SR.static); disp(E.meta);
disp('--- members of Me vs Ms'); disp(size(r62.Me.members)); disp(size(r62.Ms.members));
disp('--- I.S'); disp(r62.I.S); disp(r62.I.src);
