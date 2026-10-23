function files = exportDrawings(car, folder, opts)
%EXPORTDRAWINGS Write the dimensioned corner drawings (cad/cornerDrawing.m)
% for both corners as PNG and PDF into folder, with the tube schedule when
% opts.structure (suspensionStructure output) is given or opts.withStructure
% is true (runs it, ~10 s).
%
%   files = exportDrawings(car, folder)
%   files = exportDrawings(car, folder, opts)
if nargin < 3 || isempty(opts), opts = struct(); end
if ~isfolder(folder), mkdir(folder); end
S = getfield_or(opts, 'structure', []);
if isempty(S) && getfield_or(opts, 'withStructure', false), S = suspensionStructure(car); end
files = {};
for corner = {'front', 'rear'}
    fig = figure('Visible', 'off', 'Position', [100 100 1600 1100], 'Color', 'w');
    cornerDrawing(fig, car, corner{1}, struct('structure', S, 'theme', 'light'));
    for ext = {'png', 'pdf'}
        files{end+1} = fullfile(folder, sprintf('drawing_%s.%s', corner{1}, ext{1})); %#ok<AGROW>
        exportgraphics(fig, files{end}, 'Resolution', 150, 'BackgroundColor', 'w', 'ContentType', ternary(strcmp(ext{1}, 'pdf'), 'vector', 'image'));
    end
    close(fig);
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
