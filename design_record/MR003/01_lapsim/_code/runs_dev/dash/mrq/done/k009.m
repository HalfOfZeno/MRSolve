od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
base = @(X) 35 + 10*X/1550;  tp = 8; XE = 2061.5; X0 = 1290;
Z = struct('name',{'centre','mid','outer'},'y0',{0,200,285},'y1',{200,285,485},'xk',{1745,1745,1660},'a1',{0,8,8},'a2',{13,18,18});
zu = @(zn,X,base,X0) (X<=X0)*base(X) + (X>X0)*( (zn.a1==0)*base(min(X,zn.xk)) + (zn.a1~=0)*(base(X0)+tand(zn.a1)*(min(X,zn.xk)-X0)) + tand(zn.a2)*max(X-zn.xk,0) );
zidx = @(y) 1 + (abs(y) >= (200 + 15*(y<0))) + (abs(y) >= 285);   % right-hand step at 215
zth = @(zz,X) (X>zz.xk)*zz.a2 + (X<=zz.xk && X>X0 && zz.a1>0)*zz.a1;
% ---- gap check
res = {};
for m=1:size(mem,1)
  a = nd(mem{m,2}); b = nd(mem{m,3}); r = mem{m,4}/2;
  t = linspace(0,1,max(3,ceil(norm(b-a))))'; PP = a + t.*(b-a);
  ok = abs(PP(:,2))<=485 & PP(:,1)>=X0 & PP(:,1)<=XE; if ~any(ok), continue; end
  PP = PP(ok,:); g = zeros(size(PP,1),1);
  for i=1:size(PP,1), zz = Z(zidx(PP(i,2))); X = PP(i,1); g(i) = (PP(i,3)-(zu(zz,X,base,X0)+tp))*cosd(zth(zz,X)) - r; end
  [mg,im] = min(g); res(end+1,:) = {mem{m,1}, mg, PP(im,1), PP(im,2), PP(im,3), r}; %#ok<SAGROW>
end
[~,o] = sort(cell2mat(res(:,2))); res = res(o,:);
for i=1:8, fprintf('%-14s gap %7.2f at X %7.1f Y %7.1f Z %6.1f (OD %.2f)\n',res{i,1},res{i,2},res{i,3},res{i,4},res{i,5},2*res{i,6}); end
m = find(strcmp(mem(:,1),'DLb-PB_R')); a = nd(mem{m,2}); b = nd(mem{m,3}); r = mem{m,4}/2; t = linspace(0,1,2001)'; PP = a+t.*(b-a);
gg = arrayfun(@(i) (PP(i,3)-(zu(Z(zidx(PP(i,2))),PP(i,1),base,X0)+tp))*cosd(zth(Z(zidx(PP(i,2))),PP(i,1))) - r, 1:2001);
for tq = [0.1 0.3 0.5 0.6 0.7 0.8 0.9 1.0], i = round(tq*2000)+1; fprintf('DLb-PB_R t=%.1f Y %.1f Z %.1f gap %.2f\n',tq,PP(i,2),PP(i,3),gg(i)); end
% ---- CSV
fid = fopen(fullfile(od,'MR003_aero_reference_r6p1.csv'),'w');
fprintf(fid,'GROUP,NAME,x,y,z,note\n');
src_geo = 'MR003_aero_geometry_revA.csv (aero rev A map generator, mapgen.py)';
fprintf(fid,'WING_ENV,FW_LE_L,-746,710,NaN,"fw_te_x -346 minus fw_chord 400; Y = fw_span 1420 / 2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_LE_R,-746,-710,NaN,"fw_te_x -346 minus fw_chord 400; Y = fw_span 1420 / 2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_TE_L,-346,710,NaN,"fw_te_x; Y = fw_span / 2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_TE_R,-346,-710,NaN,"fw_te_x; Y = fw_span / 2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_LE_X,1490.9,NaN,NaN,"rw_le_x leading edge X; Y span and Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_TE_X,2052,NaN,NaN,"rw_te_x (7 mm past the design line, open item); Y span and Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_DESIGN_LINE_X,2045,NaN,NaN,"rw_design_line_x; %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_LOWEST_Z,NaN,NaN,760,"rw_low_z lowest point Z; its X/Y not given; chord 660 along the inclined chord line, 3 elements"\n');
mn = {'BT_L','BT_R','BB_L','BB_R','PT_L','PT_R','PM_L','PM_R'};
for i=1:numel(mn), p = nd(mn{i}); if mn{i}(1)=='B', nt='front wing mount (1670 N down at 30 m/s, on BT/BB)'; else, nt='rear wing pylon mount (1229 N down at 30 m/s, on PT/PM)'; end
  fprintf(fid,'WING_MOUNT,%s,%.4f,%.4f,%.4f,"frame node, r6.1 skeleton; %s"\n',mn{i},p(1),p(2),p(3),nt); end
ptn = {'START','KINK','END'}; ptd = {'zone start X 1290 (diffuser start)','kink','diffuser end X 2061.5'}; surfn = {'UNDER','TOP'};
for iz=1:3
  z = Z(iz); xs = [X0 z.xk XE];
  for sd = {'L',1; 'R',-1; 'C',0}'
    sdn = sd{1}; sg = sd{2};
    y0 = z.y0; y1 = z.y1; if sg<0, if iz==1, y1=215; elseif iz==2, y0=215; end, end
    if sdn=='C'
        if iz~=1, continue; end
        edges = 0;
    else
        edges = [y0 y1]; if iz==1, edges = y1; end   % Y=0 written once as C
    end
    for ye = edges
      for q = 1:3
        X = xs(q); zu0 = zu(z,X,base,X0); yy = sg*ye;
        for surf = 1:2
          fprintf(fid,'DIFFUSER_R2,%s_Y%d_%s_%s_%s,%.3f,%.3f,%.3f,"zone %s |Y| %d-%d (%s side); underside Z=35+10X/1550 on the flat part, panel 8 mm (vertical offset); %s%s"\n',upper(z.name),ye,sdn,surfn{surf},ptn{q},X,yy,zu0+(surf-1)*tp,z.name,y0,y1,sdn,ptd{q},iff(sg<0&&ye==215,'; RIGHT step moved 200 -> 215 mm (coordinator remedy b)',''));
        end
      end
    end
  end
end
fclose(fid);
% rear view
fig = figure('Visible','off','Position',[100 100 1500 500]); ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
Xp = 1729; Ys = linspace(-485,485,1500); zt = arrayfun(@(y) zu(Z(zidx(y)),Xp,base,X0)+tp, Ys);
plot(ax,Ys,zt,'b-','LineWidth',2); plot(ax,Ys,zt-tp,'b--'); th=linspace(0,2*pi,30);
for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); r=mem{m,4}/2;
  if abs(a(1)-b(1))<1
    if abs(a(1)-Xp)<30, plot(ax,[a(2) b(2)],[a(3) b(3)],'-','Color',[0.8 0 0],'LineWidth',1.5); plot(ax,a(2)+r*cos(th),a(3)+r*sin(th),'r-'); plot(ax,b(2)+r*cos(th),b(3)+r*sin(th),'r-'); end
  elseif (a(1)-Xp)*(b(1)-Xp)<=0, t=(Xp-a(1))/(b(1)-a(1)); p=a+t*(b-a); plot(ax,p(2)+r*cos(th),p(3)+r*sin(th),'k-'); end
end
axis(ax,[-500 500 0 250]); xlabel(ax,'Y (mm, left +)'); ylabel(ax,'Z (mm)'); title(ax,'Rear view, section X = 1729: roof top (blue; right step at |Y| 215, left 200), underside (dashed), tube sections (black), members in plane (red)');
exportgraphics(fig,fullfile(od,'MR003_diffuser_r2_rear.png'),'Resolution',110); close(fig);
function s = iff(c,a,b), if c, s=a; else, s=b; end, end
