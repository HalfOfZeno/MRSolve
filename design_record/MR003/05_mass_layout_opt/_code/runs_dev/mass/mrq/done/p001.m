load('runs\_dev\frame2\r6p1_final.mat'); load('runs\_dev\frame2\r6_inputs.mat');
whos
disp(fieldnames(r61)'); disp(fieldnames(r61.o)'); Q = r61.o.Q; disp(fieldnames(Q)'); R = Q.R; disp(fieldnames(R)');
fn = fieldnames(R); for k = 1:numel(fn), fprintf('%s: %s %s\n', fn{k}, class(R.(fn{k})), mat2str(size(R.(fn{k})))); end
disp(Q.cases); disp(Q.kind); disp(Q.allow); disp(Q.info)
Mb = r61.Ms.members; pat = {'EA','EB','EC','ED','ELa','ELb','DLa','DHa','DLb','DHb'};
ix = ismember(Mb.a, pat) | ismember(Mb.b, pat); disp(Mb(ix, :))
nn = {'EA','EB','EC','ED','ELa','ELb','DLa','DHa','DLb','DHb','M8','ME','PB','PM','M8_','ME_','PB_','PM_'};
for k = 1:numel(nn), if isfield(r61.Ms.allNodes, nn{k}), fprintf('%s %s\n', nn{k}, mat2str(round(r61.Ms.allNodes.(nn{k}), 1))); end, end
T = Q.table; ix = contains(T.member, pat); disp(T(ix, :))
disp(r61.Ms.tubes)
disp(fieldnames(ko5)'); disp(size(ko5.cloud)); disp(ko5.rearKO); 
try, disp(struct2table(ko5.rearKO)), catch, end
S = r61.I.S; disp(S.engine); disp(S.diff);
disp(fieldnames(r61.I)')
