function M = bfeEdit(M, varargin)
%BFEEDIT Edit a bfeModel member list: M = bfeEdit(M, 'del', {a b; ...}, 'add', {a b mirror cls tube note; ...},
%   'tube', {a b code; ...}, 'retube', {fromCode toCode})   (members matched on a, b exactly as written in M.members)
for k = 1:2:numel(varargin)
    v = varargin{k + 1};
    switch varargin{k}
        case 'del'
            for j = 1:size(v, 1)
                i = strcmp(M.members.a, v{j,1}) & strcmp(M.members.b, v{j,2});
                if ~any(i), error('bfeEdit:del', 'no member %s-%s', v{j,1}, v{j,2}); end
                M.members(i, :) = [];
            end
        case 'add'
            M.members = [M.members; cell2table(v, 'VariableNames', M.members.Properties.VariableNames)];
        case 'tube'
            for j = 1:size(v, 1)
                i = strcmp(M.members.a, v{j,1}) & strcmp(M.members.b, v{j,2});
                if ~any(i), error('bfeEdit:tube', 'no member %s-%s', v{j,1}, v{j,2}); end
                M.members.tube(i) = v(j, 3);
            end
        case 'retube'
            M.members.tube(strcmp(M.members.tube, v{1})) = v(2);
    end
end
end
