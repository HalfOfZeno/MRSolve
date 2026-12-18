% st_fw.m (script; 21 Nov 2026, SHADOW runs/_dev/steer) - ergonomics r2 footwell re-check (tapered foot / shin capsules incl. shoe, margin 10, poses B_M95 / B_F5 / E90_M95)
% of the adopted steering (TRI Y 164.75), the TRI Y 144.75 variant (e091) and r6.3e as issued, both sides, full rack travel x heave (fwCheck.m). Writes issue/st_fw_report.txt + .mat.
clear fwCheck st_eval; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); OUTS = fullfile(ST, 'issue');
fid = fopen(fullfile(OUTS, 'st_fw_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
Z3 = load(fullfile(ST, 'st_solve3.mat')); m3 = Z3.MX(find(strcmp({Z3.MX.test}, 'no relaxation, footwell >= 17 (r6.3e) balanced'), 1));
V = {'adopted (TRI Y 164.75)', [m3.TRI([1 3 2]) m3.TRO]; 'variant (TRI Y 144.75, e091)', [-122.72 309.1408 144.75 -104.81906 554.83373 340.32774]; 'r6.3e as issued', [STB.c0.tie.inner([1 3 2]) STB.c0.tie.outer]};
capsF = fullfile(ST, 'MR003_footwell_capsules_r2.csv'); FW = struct('name', {}, 'R', {});
say('FOOTWELL r2 check (%s): clearance = distance - part r - capsule r - margin 10; < 0 = clash. Rack travel %.2f mm (+-%.2f), heave -30 / 0 / +30.\n', capsF, STB.rp.rackTravel, STB.rp.rackTravel / 2);
for k = 1:size(V, 1), say('\n%s:\n', V{k, 1}); FW(k).name = V{k, 1}; FW(k).R = fwCheck(V{k, 2}, STB, capsF, say); end
save(fullfile(OUTS, 'st_fw.mat'), 'FW', 'V'); fclose(fid);
