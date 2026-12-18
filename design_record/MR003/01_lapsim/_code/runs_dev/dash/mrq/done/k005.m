od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
base = @(X) 35 + 10*X/1550;  tp = 8; XE = 2061.5; X0 = 1290;
% zone definitions: name, Y0, Y1, kink X, kink angle, start slope angle(deg) from X0 (0 = flat)
Z = struct('name',{'centre','mid','outer'},'y0',{0,200,285},'y1',{200,285,485},'xk',{1745,1745,1660},'a1',{0,8,8},'a2',{13,18,18});
under = @(z,X) arrayfun(@(x) zu(z,x,base,X0), X);
fid = fopen(fullfile(od,'MR003_aero_reference_r6p1.csv'),'w');
fprintf(fid,'GROUP,NAME,x,y,z,note\n');
src_geo = 'MR003_aero_geometry_revA.csv (aero rev A map generator mapgen.py)';
% wing envelope (only what the data file holds)
fprintf(fid,'WING_ENV,FW_LE_L,-746,710,NaN,"fw_te_x -346 minus fw_chord 400; Y = fw_span 1420 /2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_LE_R,-746,-710,NaN,"fw_te_x -346 minus fw_chord 400; Y = fw_span 1420 /2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_TE_L,-346,710,NaN,"fw_te_x; Y = fw_span/2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,FW_TE_R,-346,-710,NaN,"fw_te_x; Y = fw_span/2; Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_LE_X,1490.9,NaN,NaN,"rw_le_x leading edge X; Y span and Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_TE_X,2052,NaN,NaN,"rw_te_x; 7 mm past the design line (open item); Y span and Z not in %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_DESIGN_LINE_X,2045,NaN,NaN,"rw_design_line_x; %s"\n',src_geo);
fprintf(fid,'WING_ENV,RW_LOWEST_Z,NaN,NaN,760,"rw_low_z lowest point Z; X/Y of that point not given; chord 660 along inclined chord line, 3 elements"\n');
% mounts
mn = {'BT_L','BT_R','BB_L','BB_R','PT_L','PT_R','PM_L','PM_R'};
for i=1:numel(mn), p = nd(mn{i}); if mn{i}(1)=='B', nt='front wing mount (1670 N down at 30 m/s, on BT/BB)'; else, nt='rear wing pylon mount (1229 N down at 30 m/s, on PT/PM)'; end
  fprintf(fid,'WING_MOUNT,%s,%.4f,%.4f,%.4f,"frame node r6.1 skeleton; %s"\n',mn{i},p(1),p(2),p(3),nt); end
% diffuser
ang = struct();
for iz=1:3
  z = Z(iz); xs = [X0 z.xk XE];
  edges = [z.y0 z.y1]; 
  for ye = edges
    sides = {'L',1; 'R',-1}; if ye==0, sides = {'C',0}; end
    for s = 1:size(sides,1)
      for q = 1:3
        X = xs(q); zu0 = zu(z,X,base,X0); yy = sides{s,2}*ye;
        for surf = 1:2
          if surf==1, sn='UNDER'; zz=zu0; else, sn='TOP'; zz=zu0+tp; end
          fprintf(fid,'DIFFUSER_R2,%s_Y%d_%s_%s_%s,%.3f,%.3f,%.3f,"zone %s |Y| %d-%d; %s; point %s (%s)"\n',upper(z.name),ye,sides{s,1},sn,{'START','KINK','END'}{q},X,yy,zz,z.name,z.y0,z.y1,'floor underside Z=35+10X/1550, panel 8 mm vertical offset',{'zone start X 1290 (diffuser start)','kink','diffuser end X 2061.5'}{q},sn);
        end
      end
    end
  end
end
fclose(fid);
% ---- frame vs roof top
fprintf('--- members vs roof top (centre-line minus tube r), X %g..%g, |Y|<=485 ---\n',X0,XE);
res = {};
for m=1:size(mem,1)
  a = nd(mem{m,2}); b = nd(mem{m,3}); r = mem{m,4}/2;
  t = linspace(0,1,max(3,ceil(norm(b-a))))'; P = a + t.*(b-a);
  ok = abs(P(:,2))<=485 & P(:,1)>=X0 & P(:,1)<=XE; if ~any(ok), continue; end
  P = P(ok,:); g = zeros(size(P,1),1);
  for i=1:size(P,1)
    ay = abs(P(i,2)); iz = find(ay>=[Z.y0],1,'last'); zz = Z(iz);
    X = P(i,1); zt = zu(zz,X,base,X0)+tp;
    th = 0; if X>zz.xk, th = zz.a2; elseif X>X0, th = zz.a1; end; if iz==1 && X<=zz.xk, th = 0; end
    g(i) = (P(i,3)-zt)*cosd(th) - r;
  end
  [mg,im] = min(g); res(end+1,:) = {mem{m,1}, mg, P(im,1), P(im,2), P(im,3), r}; %#ok<SAGROW>
end
[~,o] = sort(cell2mat(res(:,2))); res = res(o,:);
for i=1:min(size(res,1),20), fprintf('%-14s gap %7.2f  at X %7.1f Y %7.1f Z %6.1f (r %.2f)\n',res{i,1},res{i,2},res{i,3},res{i,4},res{i,5},res{i,6}); end
fprintf('members in region: %d ; <15 mm: %d ; <0: %d\n', size(res,1), nnz(cell2mat(res(:,2))<15), nnz(cell2mat(res(:,2))<0));
% sanity values
fprintf('centre underside at 1745: %.3f ; end: %.3f ; mid k: %.3f end %.3f; outer k %.3f end %.3f\n', zu(Z(1),1745,base,X0), zu(Z(1),XE,base,X0), zu(Z(2),1745,base,X0), zu(Z(2),XE,base,X0), zu(Z(3),1660,base,X0), zu(Z(3),XE,base,X0));
% ---- figures
cols = {[0 0.5 0],[0.8 0.4 0],[0.6 0 0.6]};
fig = figure('Visible','off','Position',[100 100 1500 900]); ax = axes(fig); hold(ax,'on'); grid(ax,'on');
for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); if max([a(1) b(1)])<1100, continue; end; plot(ax,[a(1) b(1)],[a(3) b(3)],'-','Color',[0.3 0.3 0.3]); end
Xs = linspace(X0,XE,300);
for iz=1:3, plot(ax,Xs,arrayfun(@(x) zu(Z(iz),x,base,X0)+tp,Xs),'-','Color',cols{iz},'LineWidth',2,'DisplayName',Z(iz).name); end
Xf = linspace(1100,X0,20); plot(ax,Xf,base(Xf)+tp,'k-','LineWidth',2);
axis(ax,[1100 2150 -20 800]); legend(ax,'Location','northwest'); xlabel(ax,'X (mm)'); ylabel(ax,'Z (mm)');
title(ax,'MR003 r6.1: diffuser r2 roof top (zone lines, |Y| bands) and frame members, side view (not equal scale in Z)');
exportgraphics(fig,fullfile(od,'MR003_diffuser_r2_side.png'),'Resolution',110); clf(fig); ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
Xp = 1729; Ys = linspace(-485,485,1000); zt = arrayfun(@(y) zu(Z(find(abs(y)>=[Z.y0],1,'last')),Xp,base,X0)+tp, Ys);
plot(ax,Ys,zt,'b-','LineWidth',2); plot(ax,Ys,zt-tp,'b--');
for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); r=mem{m,4}/2;
  if abs(a(1)-b(1))<1, if abs(a(1)-Xp)<30, plot(ax,[a(2) b(2)],[a(3) b(3)],'-','Color',[0.8 0 0],'LineWidth',1.5); th=linspace(0,2*pi,30); for e=[a;b]', plot(ax,e(2)+r*cos(th),e(3)+r*sin(th),'r-'); end, end
  elseif (a(1)-Xp)*(b(1)-Xp)<=0, t=(Xp-a(1))/(b(1)-a(1)); p=a+t*(b-a); th=linspace(0,2*pi,30); plot(ax,p(2)+r*cos(th),p(3)+r*sin(th),'k-'); end
end
axis(ax,[-500 500 0 250]); xlabel(ax,'Y (mm, left +)'); ylabel(ax,'Z (mm)'); title(ax,'Rear view, section X = 1729: roof top (blue), underside (dashed), tube sections (black), members lying in the plane (red)');
exportgraphics(fig,fullfile(od,'MR003_diffuser_r2_rear.png'),'Resolution',110); close(fig);
function z = zu(zn,X,base,X0)
  if X<=X0, z = base(X); return; end
  z0 = base(X0);
  if zn.a1==0   % centre: flat = follows the floor line to the kink
      if X<=zn.xk, z = base(X); else, z = base(zn.xk) + tand(zn.a2)*(X-zn.xk); end
  else
      if X<=zn.xk, z = z0 + tand(zn.a1)*(X-X0); else, z = z0 + tand(zn.a1)*(zn.xk-X0) + tand(zn.a2)*(X-zn.xk); end
  end
end
