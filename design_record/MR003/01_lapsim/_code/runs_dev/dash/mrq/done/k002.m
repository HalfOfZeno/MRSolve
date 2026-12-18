T = readtable(fullfile(pwd,'runs','_dev','frame2','MR003_ie_capsules_revF.csv'),'VariableNamingRule','preserve');
[u,ia] = unique(T.name,'stable'); 
for k=1:numel(u), m = strcmp(T.name,u{k}); fprintf('%-45s %-8s %-14s %-6s %-9s r=%g n=%d clrF=%g heat=%g fuel=%g\n',u{k},T.kind{ia(k)},T.group{ia(k)},T.rides{ia(k)},T.status{ia(k)},T.r_mm(ia(k)),nnz(m),T.clr_frame_mm(ia(k)),T.clr_heat_shielded_mm(ia(k)),T.clr_fuel_mm(ia(k))); end
disp(size(T));
tr = load(fullfile(pwd,'runs','_dev','frame2','tail_revF.mat')); disp(fieldnames(tr)');
for f=fieldnames(tr)', v=tr.(f{1}); fprintf('%s: %s %s\n',f{1},class(v),mat2str(size(v))); end
for k=[1 5 17 18 21], e=q1.ko5.ie(k); fprintf('ko5 %d clr=%s heat=%s fuel=%s class(status)=%s\n',k,mat2str(e.clr),mat2str(e.clrHeat),mat2str(e.clrFuel),class(e.status)); end
disp(size(q2.P0)); disp(size(q1.ko5.cloud));
