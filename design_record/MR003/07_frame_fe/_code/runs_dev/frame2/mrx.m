function mrx(code)
%MRX Run code in a private persistent workspace (18 Nov 2026, SHADOW frame2). The MATLAB session behind the MCP link is the
%  user's own interactive session, so nothing may be created in (or cleared from) the base workspace and the current folder
%  must not change: variables live in the persistent struct below, restored before and captured after each call.
%  mrx('reset') empties it.
persistent mrxW__
if isempty(mrxW__), mrxW__ = struct(); end
code = char(strjoin(string(code), newline));
if strcmp(code, 'reset'), mrxW__ = struct(); return, end
mrxF__ = fieldnames(mrxW__);
for mrxK__ = 1:numel(mrxF__), eval([mrxF__{mrxK__} ' = mrxW__.(mrxF__{mrxK__});']); end
clear mrxF__ mrxK__
mrxE__ = [];
try, eval(code); catch mrxE__, end
mrxV__ = who; mrxW__ = struct();
for mrxK__ = 1:numel(mrxV__)
    if ~ismember(mrxV__{mrxK__}, {'mrxW__', 'code', 'mrxV__', 'mrxK__', 'mrxE__'}), mrxW__.(mrxV__{mrxK__}) = eval(mrxV__{mrxK__}); end
end
if ~isempty(mrxE__), rethrow(mrxE__); end
end
