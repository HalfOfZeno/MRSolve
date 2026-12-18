type(which('bfeSplit')); disp(which('bfeGussetCredit')); t = fileread(which('bfeGussetCredit')); disp(t(1:min(end, 4500)));
disp(Ms.members(end-2:end, :)); disp(class(Ms.members.note)); disp(Ms.centreNames); disp(fieldnames(Q0.LC)'); disp(size(Q0.LC(1).F)); disp(Ms.hosts); disp(Ms.loads);
disp(Q0.gtable.Properties.VariableNames); disp(Q0.table.Properties.VariableNames); disp(r62.tubeKg); disp(r62.gq); disp(fieldnames(r62.o)'); disp(r62.o.tube_kg); disp(r62.o.gusset_kg); disp(r62.o.nGusset);
t = fileread(fullfile(R0, 'runs', '_dev', 'mrq', 'done', 'c054.m')); disp(t(1:min(end, 6000)));
t = fileread(fullfile(MH, 'rules', 'FSAE_Rules_2027_V1.txt')); L = splitlines(string(t)); k = find(contains(L, 'F.5.12') | contains(L, 'F.5.9')); for j = k', disp(j + ": " + L(j)); end
