function files = vizRenderViews(car, folder, opts)
%VIZRENDERVIEWS Write the shaded render (viz/app/vizRenderDesign.m) as
% four PNG files - design_iso / design_front / design_side / design_top -
% into folder, for the design report and for CAD / design reviews.
%
%   files = vizRenderViews(car, folder)
%   files = vizRenderViews(car, folder, opts)   opts as vizRenderDesign
%                                               (+ .resolution, default 160)
if nargin < 3 || isempty(opts), opts = struct(); end
if ~isfolder(folder), mkdir(folder); end
theme = getfield_or(opts, 'theme', 'light');
if strcmp(theme, 'dark'), bg = [0.10 0.10 0.12]; else, bg = [1 1 1]; end
fig = figure('Color', bg, 'Position', [0 0 1600 1000], 'Visible', 'off');
c = onCleanup(@() close(fig));
ax = axes(fig);
o = opts; o.theme = theme;
files = {};
for v = {'iso', 'front', 'side', 'top'}
    o.view = v{1};
    vizRenderDesign(ax, car, o);
    files{end+1} = fullfile(folder, ['design_' v{1} '.png']); %#ok<AGROW>
    exportgraphics(ax, files{end}, 'Resolution', getfield_or(opts, 'resolution', 160), 'BackgroundColor', bg);
end
end
