[s1_, o1_] = system('start "MRQMASS" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mrq\launch_mrq_mass.bat"');
[s2_, o2_] = system('start "MRQDASH" /B "C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mrq\launch_mrq_dash.bat"');
fprintf('mass instance launch %d, dash instance launch %d\n', s1_, s2_);
% save the like-for-like r6 baseline model for the mass study (pinned carrier legs, before sizing) and the leg list
Mbase = Mq; legs = leg; save(fullfile(F2, 'r6_baseline_for_mass_study.mat'), 'Mbase', 'legs', 'sel');
[~, mem_] = system('wmic OS get FreePhysicalMemory,TotalVisibleMemorySize /Value'); disp(strtrim(mem_));
