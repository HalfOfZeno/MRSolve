od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
mem = {}; 
for i=1:numel(L)
    s = char(L(i)); if isempty(s) || s(1)=='#', continue; end
    c = strsplit(s,',','CollapseDelimiters',false);
    if strcmp(c{1},'MEMBER'), mem(end+1,:) = {c{2},c{3},c{4},str2double(c{7}),str2double(c{8})}; end %#ok<SAGROW>
end
disp(mem(1:3,:)); disp(unique(cell2mat(mem(:,4)))');
base = @(X) 35 + 10*X/1550;  tp = 8; XE = 2061.5; X0 = 1290;
Z = struct('name',{'centre','mid','outer'},'y0',{0,200,285},'y1',{200,285,485},'xk',{1745,1745,1660},'a1',{0,8,8},'a2',{13,18,18});
zu = @(zn,X,base,X0) (X<=X0)*base(X) + (X>X0)*( (zn.a1==0)*base(min(X,zn.xk)) + (zn.a1~=0)*(base(X0)+tand(zn.a1)*(min(X,zn.xk)-X0)) + tand(zn.a2)*max(X-zn.xk,0) );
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
    th = 0; if X>zz.xk, th = zz.a2; elseif X>X0 && zz.a1>0, th = zz.a1; end
    g(i) = (P(i,3)-zt)*cosd(th) - r;
  end
  [mg,im] = min(g); res(end+1,:) = {mem{m,1}, mg, P(im,1), P(im,2), P(im,3), r, mem{m,2}, mem{m,3}}; %#ok<SAGROW>
end
[~,o] = sort(cell2mat(res(:,2))); res = res(o,:);
for i=1:min(size(res,1),16), fprintf('%-14s gap %7.2f  at X %7.1f Y %7.1f Z %6.1f (r %.3f)\n',res{i,1},res{i,2},res{i,3},res{i,4},res{i,5},res{i,6}); end
fprintf('members in region: %d ; <15 mm: %d ; <0: %d\n', size(res,1), nnz(cell2mat(res(:,2))<15), nnz(cell2mat(res(:,2))<0));
% DLa-DLb along its length: gap at ends and over Y
for nm = {'DLa-DLb','PB_L-DLa','DLb-PB_R'}
  m = find(strcmp(mem(:,1),nm{1})); a = nd(mem{m,2}); b = nd(mem{m,3}); r = mem{m,4}/2; t = linspace(0,1,7)'; P = a+t.*(b-a);
  for i=1:7, ay=abs(P(i,2)); iz=find(ay>=[Z.y0],1,'last'); zz=Z(iz); X=P(i,1); zt=zu(zz,X,base,X0)+tp; th=0; if X>zz.xk, th=zz.a2; elseif X>X0 && zz.a1>0, th=zz.a1; end
    fprintf('%s t=%.2f X %.1f Y %.1f Z %.1f zone %s roofTop %.2f gap %.2f\n',nm{1},t(i),X,P(i,2),P(i,3),zz.name,zt,(P(i,3)-zt)*cosd(th)-r); end
end
cols = {[0 0.5 0],[0.8 0.4 0],[0.6 0 0.6]};
fig = figure('Visible','off','Position',[100 100 1500 900]); ax = axes(fig); hold(ax,'on'); grid(ax,'on');
for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); if max([a(1) b(1)])<1100, continue; end; plot(ax,[a(1) b(1)],[a(3) b(3)],'-','Color',[0.3 0.3 0.3]); end
Xs = linspace(X0,XE,300);
for iz=1:3, plot(ax,Xs,arrayfun(@(x) zu(Z(iz),x,base,X0)+tp,Xs),'-','Color',cols{iz},'LineWidth',2,'DisplayName',Z(iz).name); end
Xf = linspace(1100,X0,20); plot(ax,Xf,base(Xf)+tp,'k-','LineWidth',2,'DisplayName','floor ahead of X 1290');
axis(ax,[1100 2150 -20 800]); legend(ax,'Location','northwest'); xlabel(ax,'X (mm)'); ylabel(ax,'Z (mm)');
title(ax,'MR003 r6.1: diffuser r2 roof top by |Y| zone, with frame members, side view (Z exaggerated)');
exportgraphics(fig,fullfile(od,'MR003_diffuser_r2_side.png'),'Resolution',110); clf(fig); ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
Xp = 1729; Ys = linspace(-485,485,1000); zt = arrayfun(@(y) zu(Z(find(abs(y)>=[Z.y0],1,'last')),Xp,base,X0)+tp, Ys);
plot(ax,Ys,zt,'b-','LineWidth',2); plot(ax,Ys,zt-tp,'b--'); th=linspace(0,2*pi,30);
for m=1:size(mem,1), a=nd(mem{m,2}); b=nd(mem{m,3}); r=mem{m,4}/2;
  if abs(a(1)-b(1))<1
    if abs(a(1)-Xp)<30, plot(ax,[a(2) b(2)],[a(3) b(3)],'-','Color',[0.8 0 0],'LineWidth',1.5); plot(ax,a(2)+r*cos(th),a(3)+r*sin(th),'r-'); plot(ax,b(2)+r*cos(th),b(3)+r*sin(th),'r-'); end
  elseif (a(1)-Xp)*(b(1)-Xp)<=0, t=(Xp-a(1))/(b(1)-a(1)); p=a+t*(b-a); plot(ax,p(2)+r*cos(th),p(3)+r*sin(th),'k-'); end
end
axis(ax,[-500 500 0 250]); xlabel(ax,'Y (mm, left +)'); ylabel(ax,'Z (mm)'); title(ax,'Rear view, section X = 1729: roof top (blue), underside (dashed), tube sections (black), members in the plane (red)');
exportgraphics(fig,fullfile(od,'MR003_diffuser_r2_rear.png'),'Resolution',110); close(fig);
