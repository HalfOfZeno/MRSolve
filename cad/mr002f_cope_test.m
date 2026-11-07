function msg = mr002f_cope_test(member, boundaries, doIt, opt)
%MR002F_COPE_TEST (6 Nov 2026) coped end trim through .NET: InsertWeldmentTrimFeature2 with the body arrays passed as
% DispatchWrapper[] (SAFEARRAY of VT_DISPATCH - what the SOLIDWORKS API wants; a VARIANT array is accepted and dropped).
% member = 'toe_lateral', boundaries = {'rear_lower_rail_L','rear_lower_rail_R'}; doIt = true creates the feature.
NET.addAssembly('C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist\SolidWorks.Interop.sldworks.dll');

sw = System.Runtime.InteropServices.Marshal.GetActiveObject('SldWorks.Application');
call = @(o, name, args) o.GetType().InvokeMember(name, System.Reflection.BindingFlags.InvokeMethod, [], o, args);
prop = @(o, name) o.GetType().InvokeMember(name, System.Reflection.BindingFlags.GetProperty, [], o, []);
d = prop(sw, 'ActiveDoc'); fm = prop(d, 'FeatureManager');
tb = bodiesOf(d, ['SM_' member], call); bb = {};
for k = 1:numel(boundaries), bb = [bb, bodiesOf(d, ['SM_' boundaries{k}], call)]; end %#ok<AGROW>
A = NET.createArray('System.Object', numel(tb)); for k = 1:numel(tb), A(k) = System.Runtime.InteropServices.DispatchWrapper(tb{k}); end
Bd = NET.createArray('System.Object', numel(bb)); for k = 1:numel(bb), Bd(k) = System.Runtime.InteropServices.DispatchWrapper(bb{k}); end
n0 = double(call(d, 'GetFeatureCount', []));
msg = sprintf('%s: %d bodies to trim, %d boundary bodies, features %d', member, numel(tb), numel(bb), n0);
if ~doIt, return, end
args = NET.createArray('System.Object', 5); args(1) = int32(4); if nargin < 4, opt = 5; end; args(2) = int32(opt); args(3) = 0.0; args(4) = A; args(5) = Bd;
f = call(fm, 'InsertWeldmentTrimFeature2', args);
n1 = double(call(d, 'GetFeatureCount', []));
msg = sprintf('%s -> %d (returned %d)', msg, n1, ~isempty(f));
if n1 > n0
    a1 = NET.createArray('System.Object', 1); a1(1) = ['TC_' member];
    try, f.GetType().InvokeMember('Name', System.Reflection.BindingFlags.SetProperty, [], f, a1); catch, end
end
end

function B = bodiesOf(d, fname, call)
B = {}; a = NET.createArray('System.Object', 1); a(1) = fname;
f = call(d, 'FeatureByName', a); if isempty(f), return, end
fc = call(f, 'GetFaces', []); if isempty(fc), return, end
nm = {};
for k = 1:fc.Length
    b = call(fc(k), 'GetBody', []); n = char(b.GetType().InvokeMember('Name', System.Reflection.BindingFlags.GetProperty, [], b, []));
    if ~any(strcmp(nm, n)), nm{end + 1} = n; B{end + 1} = b; end %#ok<AGROW>
end
end
