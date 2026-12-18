addpath(fullfile(pwd,'runs','_dev','frame')); addpath(fullfile(pwd,'runs','_dev','frame2'),'-begin');
q1 = load(fullfile(pwd,'runs','_dev','frame2','r6_inputs.mat')); ko5 = q1.ko5;
q2 = load(fullfile(pwd,'runs','_dev','frame2','ie_revG_plenum.mat')); disp(fieldnames(q2)');
fr = load(fullfile(pwd,'runs','_dev','frame2','r6p1_final.mat')); r61 = fr.r61;
disp(fieldnames(ko5)');
for k=1:22, e=ko5.ie(k); fprintf('%2d %-34s %-8s r=%g n=%d rides=%s st=%s | P1=%s Pend=%s\n',k,e.name,e.kind,e.r(1),size(e.P,1),string(e.rides),string(e.status),mat2str(e.P(1,:),5),mat2str(e.P(end,:),5)); end
disp(size(q2.PG)); disp(class(ko5.ie(1).rides));
disp(fieldnames(ko5.ie)');
car = []; try, disp(fieldnames(ko5.cloud)'); catch, disp(size(ko5.cloud)); end
disp(fieldnames(r61)');
