od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
% ---- skeleton parse
L = readlines(fullfile(pwd,'runs','_dev','frame2','MR003_frame_r6p1_skeleton.csv'));
nd = containers.Map(); mem = {}; hoops = {};
for i=1:numel(L)
    s = char(L(i)); if isempty(s) || s(1)=='#', continue; end
    c = strsplit(s,',','CollapseDelimiters',false);
    switch c{1}
        case 'POINT', nd(c{2}) = [str2double(c{4}) str2double(c{5}) str2double(c{6})];
        case 'MEMBER', mem(end+1,:) = {c{2},c{3},c{4},str2double(c{7}),str2double(c{8})}; %#ok<SAGROW> name n1 n2 OD wall
        case 'HOOP', hoops(end+1,:) = {c{2}, c{7}, str2double(c{6}), str2double(c{5})}; %#ok<SAGROW>
    end
end
fprintf('members %d hoops %d\n', size(mem,1), size(hoops,1));
disp(mem(1:3,:)); disp(hoops(:,1:2));
% ---- clearance per capsule (tube members only)
C = Rc.clear; sel = ~ismember(C.cls,{'plate','engine','mount'}); Ct = C(sel,:);
fprintf('classes: %s\n', strjoin(unique(C.cls)',','));
[u,~,g] = unique(Ct.ieCapsule,'stable');
fprintf('--- min tube-member margin per capsule (mm, after 15+3.2 / 15+4.0) ---\n');
for k=1:numel(u), idx = find(g==k); [mn,im] = min(Ct.ieMargin_mm(idx)); j = idx(im); fprintf('%-46s %8.1f  %-12s cls=%s tube=%s (n members nearest to it: %d)\n',u{k},mn,Ct.member{j},Ct.cls{j},Ct.tube{j},numel(idx)); end
fprintf('overall tube min %.1f ; Rc.ieMinMargin %.1f\n', min(Ct.ieMargin_mm), Rc.ieMinMargin);
fprintf('all-class min %.1f\n', min(C.ieMargin_mm));
% ---- rule CV 3.1.2
for k=[17 18 21]
  P = ie(k).P; r = ie(k).r(1); fprintf('%s: rearmost X %.1f (axis %.1f + r %.1f) highest Z %.1f\n', ie(k).name, max(P(:,1))+r, max(P(:,1)), r, max(P(:,3))+r);
end
xo = max(ie(18).P(:,1))+ie(18).r(1); zo = max(ie(18).P(:,3))+ie(18).r(1);
fprintf('outlet: behind rear axle %.1f vs 450 -> margin %.1f ; height %.1f vs 600 -> margin %.1f\n', xo-1550, 450-(xo-1550), zo, 600-zo);
% ---- muffler vs RU rear leg
A0 = nd('RURAI_R'); B0 = nd('RUBJO_R'); fprintf('leg %s -> %s\n',mat2str(A0,6),mat2str(B0,6));
Mp = ie(17).P; rm = ie(17).r(1);
t = linspace(0,1,2001)'; 
for dz = [-30 0 30]
  B = B0 + [0 0 dz]; Q = A0 + t.*(B-A0);
  best = inf;
  for a = 1:size(Mp,1)-1
     s = linspace(0,1,401)'; S = Mp(a,:) + s.*(Mp(a+1,:)-Mp(a,:));
     D = pdist2(S,Q); best = min(best,min(D(:)));
  end
  fprintf('dz %+d : axis-axis dist %.2f ; surface gap %.2f (r63 + leg 9.5)\n', dz, best, best-rm-9.5);
end
% ---- figures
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
    if k==19, P = double(e.P); h = convhull(P(:,ii(1)),P(:,ii(2))); plot(ax,P(h,ii(1)),P(h,ii(2)),'-','Color',col,'LineWidth',2); continue; end
    P = e.P; plot(ax,P(:,ii(1)),P(:,ii(2)),'-','Color',col,'LineWidth',1);
    for i=1:2:size(P,1), rr=e.r(1); rectangle(ax,'Position',[P(i,ii(1))-rr P(i,ii(2))-rr 2*rr 2*rr],'Curvature',[1 1],'EdgeColor',col,'LineWidth',0.4); end
  end
  xlabel(ax,labs{v,1}); ylabel(ax,labs{v,2}); title(ax,sprintf('MR003 r6.1 frame + rev G I/E capsules (%s); grey = engine cloud hull, blue intake, red exhaust, light grey = reserve',fn{v}),'Interpreter','none');
  if v==2, set(ax,'YDir','normal'); end
  exportgraphics(fig,fullfile(od,fn{v}),'Resolution',110);
end
close(fig);
