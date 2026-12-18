% frame r6 final checks (18 Nov 2026, SHADOW frame2): clearances with the IE rev G plenum, pickup-node test, views
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
F2 = fullfile(r,'runs','_dev','frame2'); Q0 = load(fullfile(F2,'r6_inputs.mat')); W = load(fullfile(F2,'r6_final_work.mat')); G = load(fullfile(F2,'ie_revG_plenum.mat'));
fid = fopen(fullfile(F2,'r6_final_clear.txt'),'w');
try
    ko = Q0.ko5; fprintf(fid, 'ko fields: %s; ie(19) %s P %s -> rev G %s\n', strjoin(fieldnames(ko)', ', '), ko.ie(19).name, mat2str(size(ko.ie(19).P)), mat2str(size(G.PG))); ko.ie(19).P = G.PG;
    t0 = tic; Rc = bfeR3Solve(W.Ms, Q0.I5.S, ko); el = toc(t0); fprintf(fid, 'bfeR3Solve with clearances: %.0f s; fields %s\n', el, strjoin(fieldnames(Rc)', ', '));
    save(fullfile(F2,'r6_final_clear.mat'), 'Rc', 'el');
catch e
    fprintf(fid, 'ERROR %s\n', getReport(e, 'extended', 'hyperlinks', 'off'));
end
fprintf(fid, 'done\n'); fclose(fid);
