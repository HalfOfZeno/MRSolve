function P = pagePending(parent, title, milestone)
%PAGEPENDING Placeholder for a dashboard page that arrives at a later migration milestone (DESIGN.md section 9).
% The legacy app (MRSolveLegacyApp) still has the equivalent page until milestone M7.
g = uigridlayout(parent, [2 1]); g.RowHeight = {40, '1x'};
uilabel(g, 'Text', sprintf('%s: arrives with dashboard milestone %s (docs/refactor/dashboard_DESIGN.md section 9).', title, milestone), ...
    'FontWeight', 'bold');
uilabel(g, 'Text', 'Until then the legacy app has this page: MRSolveLegacyApp(carDefault()).', 'VerticalAlignment', 'top');
P = struct('title', title, 'render', @(varargin) []);
end
