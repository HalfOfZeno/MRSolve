% rev A aero map on MR003A (F04F + R05A, cache c422c1c6fe704358): direct fsScoreCar per clearance / hole pair (17 Nov 2026). Shadow job; reads only.
root = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(root); setup;
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Q = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Q.out.car;
C = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); f = fieldnames(C); ctx = C.(f{1});
fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
cand = {NaN,'','' ; 90,'M','M'; 100,'M','M'; 110,'M','M'; 120,'M','M'; 90,'H','M'; 90,'L','M'; 90,'M','L'; 90,'M','H'; 90,'H','L'; 90,'L','L'; 90,'H','H'};
rows = cell(size(cand,1), 12); fid = fopen(fullfile(AD,'score_revA.txt'),'w'); try, mc = car.mass.components; for k = 1:numel(mc), if any(strncmpi(mc(k).name,{'Front wing','Rear wing','Undertray'},9)), fprintf(fid,'mass row %s %s\n', mc(k).name, jsonencode(mc(k))); end, end, catch, end
for i = 1:size(cand,1)
  c2 = car; lab = 'placeholder (ClA 5.447 x 0.8, CdA 2.106)';
  if ~isnan(cand{i,1}), for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, cand{i,1}, cand{i,2}, cand{i,3}); catch, end, end; lab = sprintf('revA full FW%d F%s R%s', cand{i,1}, cand{i,2}, cand{i,3}); end
  try, t0 = tic; S = fsScoreCar(c2, ctx, 'qss'); pu = S.pointsUncapped; pc = S.pointsCapped;
    rows(i,:) = {lab, pu.total, pc.total, S.bars(1), S.bars(2), gf(pu,'acceleration'), gf(pu,'skidpad'), gf(pu,'autocross'), gf(pu,'endurance'), gf(pu,'efficiency'), toc(t0), ''};
    fprintf(fid,'%-44s uncapped %.2f capped %.2f bars [%g %g] %.0f s\n', lab, pu.total, pc.total, S.bars(1), S.bars(2), toc(t0)); if i == 2, save(fullfile(AD,'score_revA_S_FW90MM.mat'),'S'); end
  catch e, rows(i,:) = {lab, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, e.message}; fprintf(fid,'%-44s ERROR %s\n', lab, e.message); end
end
fclose(fid); T = cell2table(rows, 'VariableNames', {'aero','uncapped','capped','barF','barR','accel','skidpad','autocross','endurance','efficiency','sec','err'}); save(fullfile(AD,'score_revA.mat'),'T');
function v = gf(s, f), if isstruct(s) && isfield(s, f), v = s.(f); else, v = NaN; end, end
