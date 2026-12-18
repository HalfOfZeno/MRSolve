function K = slSkeletonRead(file)
%SLSKELETONREAD Read a skeleton export CSV (cad/bfeExportSkeleton record format) into plain structs (20 Nov 2026).
% A reader only: nothing is computed. Used by the import stages stageFrameStructure and stageCornersPack.
%
%   K = slSkeletonRead(file)
%   K.header   cellstr, the comment lines (#)
%   K.meta     struct array .key .text                       META,key,value
%   K.param    struct array .name .value .note               PARAM,NAME,value,source
%   K.point    struct array .name .group .xyz [1x3] .note    POINT,NAME,GROUP,x,y,z,note
%   K.link     struct array .name .a .b .group               LINK,NAME,POINT_A,POINT_B,GROUP
%   K.member   struct array .label .a .b .role .tube .od .wall .mandatory .uStatic .uBuckling .note
%                                                            MEMBER,NAME,NODE_A,NODE_B,ROLE,CLASS,OD,WALL,MANDATORY,U_STATIC,U_BUCKLING,APPLICATION
%   K.hoop     struct array .name .role .tube .od .wall .nodes (cellstr) .radius [1xn] .uStatic .uBuckling .note
%                                                            HOOP,NAME,ROLE,CLASS,OD,WALL,POLYGON,U_STATIC,U_BUCKLING,APPLICATION
%   K.tab      struct array .pickup .node .axis [1x3] .kind .linkTo .load_N      TAB,PICKUP,FOOT_NODE,AX,AY,AZ,KIND,LINK_TO,LOAD_N
%   K.gusset   struct array .node .memberA .memberB .leg_mm .t_mm                GUSSET,NODE,MEMBER_A,MEMBER_B,LEG_MM,T_MM
%   K.counts   struct array .tag .n (rows per record tag, in file order of first appearance)
% A row with an unknown tag is counted in K.counts and otherwise ignored. Units: mm, N (the file's own).
if ~isfile(file), error('MRSolve:skeleton:file', 'Skeleton file not found: %s', file); end
tx = cellstr(readlines(file, 'Encoding', 'UTF-8'));
K = struct('header', {{}}, ...
    'meta', struct('key', {}, 'text', {}), ...
    'param', struct('name', {}, 'value', {}, 'note', {}), ...
    'point', struct('name', {}, 'group', {}, 'xyz', {}, 'note', {}), ...
    'link', struct('name', {}, 'a', {}, 'b', {}, 'group', {}), ...
    'member', struct('label', {}, 'a', {}, 'b', {}, 'role', {}, 'tube', {}, 'od', {}, 'wall', {}, 'mandatory', {}, ...
        'uStatic', {}, 'uBuckling', {}, 'note', {}), ...
    'hoop', struct('name', {}, 'role', {}, 'tube', {}, 'od', {}, 'wall', {}, 'nodes', {}, 'radius', {}, 'uStatic', {}, ...
        'uBuckling', {}, 'note', {}), ...
    'tab', struct('pickup', {}, 'node', {}, 'axis', {}, 'kind', {}, 'linkTo', {}, 'load_N', {}), ...
    'gusset', struct('node', {}, 'memberA', {}, 'memberB', {}, 'leg_mm', {}, 't_mm', {}), ...
    'counts', struct('tag', {}, 'n', {}));
tags = {}; cnt = [];
for i = 1:numel(tx)
    s = tx{i};
    if isempty(strtrim(s)), continue, end
    if s(1) == '#', K.header{end + 1} = s; continue, end
    c = strsplit(s, ',', 'CollapseDelimiters', false);
    k = find(strcmp(tags, c{1}), 1);
    if isempty(k), tags{end + 1} = c{1}; cnt(end + 1) = 1; else, cnt(k) = cnt(k) + 1; end %#ok<AGROW>
    switch c{1}
        case 'META'
            c = pad(c, 3); K.meta(end + 1) = struct('key', c{2}, 'text', strjoin(c(3:end), ','));
        case 'PARAM'
            c = pad(c, 4); K.param(end + 1) = struct('name', c{2}, 'value', str2double(c{3}), 'note', strjoin(c(4:end), ','));
        case 'POINT'
            c = pad(c, 7);
            K.point(end + 1) = struct('name', c{2}, 'group', c{3}, 'xyz', [str2double(c{4}), str2double(c{5}), str2double(c{6})], ...
                'note', strjoin(c(7:end), ','));
        case 'LINK'
            c = pad(c, 5); K.link(end + 1) = struct('name', c{2}, 'a', c{3}, 'b', c{4}, 'group', c{5});
        case 'MEMBER'
            c = pad(c, 12);
            K.member(end + 1) = struct('label', c{2}, 'a', c{3}, 'b', c{4}, 'role', c{5}, 'tube', c{6}, 'od', str2double(c{7}), ...
                'wall', str2double(c{8}), 'mandatory', str2double(c{9}), 'uStatic', str2double(c{10}), ...
                'uBuckling', str2double(c{11}), 'note', strjoin(c(12:end), ','));
        case 'HOOP'
            c = pad(c, 10);
            cp = strsplit(c{7}, ';'); nd = cell(1, numel(cp)); rr = zeros(1, numel(cp));
            for j = 1:numel(cp), q = strsplit(cp{j}, ':'); nd{j} = q{1}; rr(j) = str2double(q{end}); end
            K.hoop(end + 1) = struct('name', c{2}, 'role', c{3}, 'tube', c{4}, 'od', str2double(c{5}), 'wall', str2double(c{6}), ...
                'nodes', {nd}, 'radius', rr, 'uStatic', str2double(c{8}), 'uBuckling', str2double(c{9}), 'note', strjoin(c(10:end), ','));
        case 'TAB'
            c = pad(c, 9);
            K.tab(end + 1) = struct('pickup', c{2}, 'node', c{3}, 'axis', [str2double(c{4}), str2double(c{5}), str2double(c{6})], ...
                'kind', c{7}, 'linkTo', c{8}, 'load_N', str2double(c{9}));
        case 'GUSSET'
            c = pad(c, 6);
            K.gusset(end + 1) = struct('node', c{2}, 'memberA', c{3}, 'memberB', c{4}, 'leg_mm', str2double(c{5}), 't_mm', str2double(c{6}));
    end
end
K.counts = struct('tag', tags, 'n', num2cell(cnt));
end

function c = pad(c, n)
if numel(c) < n, c(end + 1:n) = {''}; end
end
