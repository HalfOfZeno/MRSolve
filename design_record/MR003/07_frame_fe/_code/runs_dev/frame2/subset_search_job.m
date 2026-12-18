% frame2 subset search (17 Nov 2026): every combination of the screened pool members on the MR003A inputs (L04B stations,
% F04F + R04C corners, USIS 386), scored on the MR002G marginals: 8.8e-3 pts per N m/deg to 1000, 5.3e-3 above, 1.27 pts/kg.
% topX is required (BX hosts the front damper bracket, F04F). Hard floor K >= 749 (member logic r1 section 5).
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
Q = load(fullfile(r,'runs','_dev','hosts8','frame_I_MR003A.mat')); I = Q.I;
b0 = struct('brace','CT','frontBay','D19','usisZ',386);
bin = {'floorXbb','bhDiag','PUx','PLx','cageC','postC'}; fl = {{},{'floorX'},{'floorXC'}}; cf = {{},{'cockpitFloorX'}}; ss = {{},{'sisXN'},{'sisX'}};
rows = {}; t0 = tic;
for ib = 0:2^numel(bin)-1, pb = bin(logical(bitget(ib,1:numel(bin))));
 for a = 1:3, for c = 1:2, for s = 1:3
   pool = [{'topX'}, pb, fl{a}, cf{c}, ss{s}];
   try, Rk = bfeR3Solve(bfeModelR3(I.S,I.hpF,I.hpR,setfield(b0,'pool',pool)),I.S,struct('clear',false)); catch, continue, end
   K = Rk.K; pts = 8.8e-3*(min(K,1000)-749) + 5.3e-3*max(K-1000,0) - 1.27*Rk.mass;
   rows(end+1,:) = {strjoin(pool,'+'), K, Rk.mass, pts, sum(struct2array(Rk.views))}; %#ok<SAGROW>
 end, end, end
end
T = cell2table(rows,'VariableNames',{'pool','K','mass','pts','mech'}); T = sortrows(T,'pts','descend'); el = toc(t0);
save(fullfile(r,'runs','_dev','frame2','subset_search_uz386.mat'),'T','el'); fprintf('%d combos in %.0f s\n',height(T),el); disp(T(1:15,:));
