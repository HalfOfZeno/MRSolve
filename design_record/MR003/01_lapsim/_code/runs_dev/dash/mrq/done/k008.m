od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
P = ie(18).P; r = ie(18).r(1); disp(P);
u0 = (P(end,:)-P(end-1,:)); u0 = u0/norm(u0);
fprintf('OLD: end X %.2f cons %.2f face %.2f ; u=%s\n', P(end,1), P(end,1)+r, P(end,1)+r*sqrt(1-u0(1)^2), mat2str(u0,4));
xt = 1975 - r; idx = find(P(:,1)>xt,1);
t = (xt-P(idx-1,1))/(P(idx,1)-P(idx-1,1)); pn = P(idx-1,:) + t*(P(idx,:)-P(idx-1,:));
Pn = [P(1:idx-1,:); pn]; ie(18).P = Pn;
u = Pn(end,:)-Pn(end-1,:); u = u/norm(u);
cons = Pn(end,1)+r; face = Pn(end,1)+r*sqrt(1-u(1)^2); zt = max(Pn(:,3))+r;
fprintf('NEW: n=%d end %s u=%s cons %.2f face %.2f -> margins vs X 2000: cons %.2f face %.2f ; behind axle cons %.2f face %.2f (limit 450) ; highest Z %.2f margin %.2f (600); cut length %.2f mm\n', size(Pn,1), mat2str(Pn(end,:),6), mat2str(u,4), cons, face, 2000-cons, 2000-face, cons-1550, face-1550, zt, 600-zt, sum(vecnorm(diff(P),2,2))-sum(vecnorm(diff(Pn),2,2)));
mz = max(ie(17).P(:,1)); fprintf('muffler item17: axis end X %.1f ; cap-conservative %.1f ; flat end face %.1f (u=(1,0,0))\n', mz, mz+ie(17).r(1), mz);
save(fullfile(od,'ie_revG.mat'),'ie');
fid = fopen(fullfile(od,'MR003_ie_capsules_revG.csv'),'w');
fprintf(fid,'name,kind,group,rides,status,r_mm,clr_frame_mm,clr_heat_shielded_mm,clr_fuel_mm,i,x,y,z\n');
f = @(v) strrep(sprintf('%.10g',v),'nan','NaN');
for k=1:numel(ie)
    e = ie(k); m = find(strcmp(Tf.name,e.name),1); grp = Tf.group{m};
    if k==19, PP = Hh; else, PP = e.P; end
    for i=1:size(PP,1)
        fprintf(fid,'%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s\n',e.name,e.kind,grp,e.rides,e.status,f(e.r(1)),f(e.clr(1)),f(e.clrHeat(1)),f(e.clrFuel(1)),i-1,f(round(PP(i,1),2)),f(round(PP(i,2),2)),f(round(PP(i,3),2)));
    end
end
fclose(fid);
ko = ko5; ko.ie = ie; Rc2 = bfeR3Solve(r61.Ms, r61.I.S, ko);
C = Rc2.clear; sel = ~ismember(C.cls,{'plate','engine','mount'}); Ct = C(sel,:);
for nm = {ie(17).name, ie(18).name, ie(21).name}
  idx = find(strcmp(Ct.ieCapsule,nm{1})); if isempty(idx), fprintf('%s: not nearest to any tube member\n',nm{1}); continue; end
  [mn,im] = min(Ct.ieMargin_mm(idx)); j = idx(im); fprintf('%s: min tube margin %.1f %s (%s)\n',nm{1},mn,Ct.member{j},Ct.cls{j});
end
fprintf('Rc2.ieMinMargin %.1f\n',Rc2.ieMinMargin);
[mn,im] = min(C.ieMargin_mm); disp(C(im,:)); 
[~,o] = sort(C.ieMargin_mm); disp(C(o(1:5),{'member','cls','tube','ieMargin_mm','ieCapsule'}));
% figures
cl = double(ko5.cloud);
fig = figure('Visible','off','Position',[100 100 1500 1100]);
views = {[1 3],[1 2]}; labs = {'X (mm, rearward)','Z (mm, up)';'X (mm, rearward)','Y (mm, left)'}; fn = {'MR003_ie_revG_side.png','MR003_ie_revG_top.png'};
for v=1:2
  clf(fig); ax = axes(fig); hold(ax,'on'); axis(ax,'equal'); grid(ax,'on'); ii = views{v};
  h = convhull(cl(:,ii(1)),cl(:,ii(2))); fill(ax,cl(h,ii(1)),cl(h,ii(2)),[0.85 0.85 0.85],'EdgeColor',[0.5 0.5 0.5],'FaceAlpha',0.6);
  for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); plot(ax,[a(ii(1)) b(ii(1))],[a(ii(2)) b(ii(2))],'-','Color',[0.2 0.2 0.2],'LineWidth',1); end
  for m=1:size(hoops,1), names = strsplit(hoops{m,2},';'); Pp = zeros(numel(names),3); for q=1:numel(names), nn = strsplit(names{q},':'); Pp(q,:) = nd(nn{1}); end; plot(ax,Pp(:,ii(1)),Pp(:,ii(2)),'-','Color',[0.2 0.2 0.2],'LineWidth',1.5); end
  for k=1:numel(ie)
    e = ie(k); if strcmp(e.kind,'intake'), col=[0 0.4 0.9]; else, col=[0.9 0.2 0.1]; end
    if strcmp(e.status,'reserve'), col = [0.6 0.6 0.6]; end
    if k==19, PP = double(e.P); h = convhull(PP(:,ii(1)),PP(:,ii(2))); plot(ax,PP(h,ii(1)),PP(h,ii(2)),'-','Color',col,'LineWidth',2); continue; end
    PP = e.P; plot(ax,PP(:,ii(1)),PP(:,ii(2)),'-','Color',col,'LineWidth',1);
    for i=1:2:size(PP,1), rr=e.r(1); rectangle(ax,'Position',[PP(i,ii(1))-rr PP(i,ii(2))-rr 2*rr 2*rr],'Curvature',[1 1],'EdgeColor',col,'LineWidth',0.4); end
  end
  xline(ax,2000,'k--','CV 3.1.2 X 2000'); 
  xlabel(ax,labs{v,1}); ylabel(ax,labs{v,2}); title(ax,sprintf('MR003 r6.1 frame + rev G I/E capsules (%s); grey = engine cloud hull, blue intake, red exhaust, light grey = reserve',fn{v}),'Interpreter','none');
  exportgraphics(fig,fullfile(od,fn{v}),'Resolution',110);
end
close(fig);
