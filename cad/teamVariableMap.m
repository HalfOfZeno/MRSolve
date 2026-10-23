function V = teamVariableMap()
%TEAMVARIABLEMAP The team's SolidWorks global variables (the F:I block of
% 'Suspension Hardpoints.xlsx', identical to equations.txt that drives the
% @SuspensionPoints sketch) mapped onto the suite's hardpoint rows.
%
% Each row: variable name, the hardpointRows descriptions it dimensions
% (one or several - the sketch shares one dimension between points), the
% axis, and 'abs' when the sketch dimension is a magnitude whose sign the
% sketch fixes itself (FLCAI_X = 150 means legs at -150 and +150).
%
% Used by hardpointsToXlsx (sheet 'Team Variables': the value each variable
% would need, with a CHECK when the suite geometry breaks the sketch's
% shared-dimension assumption) and by hardpointsFromXlsx (consistency check
% of the team's two blocks against each other - they disagreed on the
% tie-rod height by 110-133 mm when this was written, 2026-10-05).
V = struct('name', {}, 'descs', {}, 'axis', {}, 'abs', {});
F = 'Front'; R = 'Rear';
add('FLBJO_X', {[F ' Lower Wishbone Outboard (LBJ)']}, 'X', false);
add('FLBJO_Y', {[F ' Lower Wishbone Outboard (LBJ)']}, 'Y', false);
add('FL_Z',    {[F ' Lower Wishbone Outboard (LBJ)'], [F ' Lower Wishbone Inboard (Front)'], [F ' Lower Wishbone Inboard (Rear)']}, 'Z', false);
add('FLCAI_X', {[F ' Lower Wishbone Inboard (Front)'], [F ' Lower Wishbone Inboard (Rear)']}, 'X', true);
add('FLFAI_Y', {[F ' Lower Wishbone Inboard (Front)']}, 'Y', false);
add('FLRAI_Y', {[F ' Lower Wishbone Inboard (Rear)']}, 'Y', false);
add('FUBJO_X', {[F ' Upper Wishbone Outboard (UBJ)']}, 'X', true);
add('FUBJO_Y', {[F ' Upper Wishbone Outboard (UBJ)']}, 'Y', false);
add('FUBJO_Z', {[F ' Upper Wishbone Outboard (UBJ)']}, 'Z', false);
add('FUCAI_X', {[F ' Upper Wishbone Inboard (Front)'], [F ' Upper Wishbone Inboard (Rear)']}, 'X', true);
add('FUCAI_Y', {[F ' Upper Wishbone Inboard (Front)'], [F ' Upper Wishbone Inboard (Rear)']}, 'Y', false);
add('FUCAI_Z', {[F ' Upper Wishbone Inboard (Front)'], [F ' Upper Wishbone Inboard (Rear)']}, 'Z', false);
add('TR_X',    {'Tie-Rod Outboard (Steering)', 'Tie-Rod Inboard (Rack End)'}, 'X', true);
add('TRO_Y',   {'Tie-Rod Outboard (Steering)'}, 'Y', false);
add('TRO_Z',   {'Tie-Rod Outboard (Steering)'}, 'Z', false);
add('TRI_Y',   {'Tie-Rod Inboard (Rack End)'}, 'Y', false);
add('TRI_Z',   {'Tie-Rod Inboard (Rack End)'}, 'Z', false);
add('RLBJO_X', {[R ' Lower Wishbone Outboard (LBJ)']}, 'X', false);
add('RLBJO_Y', {[R ' Lower Wishbone Outboard (LBJ)']}, 'Y', false);
add('RL_Z',    {[R ' Lower Wishbone Outboard (LBJ)'], [R ' Lower Wishbone Inboard (Front)'], [R ' Lower Wishbone Inboard (Rear)']}, 'Z', false);
add('RLFAI_X', {[R ' Lower Wishbone Inboard (Front)']}, 'X', false);
add('RLRAI_X', {[R ' Lower Wishbone Inboard (Rear)']}, 'X', false);
add('RLCAI_Y', {[R ' Lower Wishbone Inboard (Front)'], [R ' Lower Wishbone Inboard (Rear)']}, 'Y', false);
add('RUBJO_X', {[R ' Upper Wishbone Outboard (UBJ)']}, 'X', false);
add('RUBJO_Y', {[R ' Upper Wishbone Outboard (UBJ)']}, 'Y', false);
add('RUBJO_Z', {[R ' Upper Wishbone Outboard (UBJ)']}, 'Z', false);
add('RUFAI_X', {[R ' Upper Wishbone Inboard (Front)']}, 'X', false);
add('RURAI_X', {[R ' Upper Wishbone Inboard (Rear)']}, 'X', false);
add('RUCAI_Y', {[R ' Upper Wishbone Inboard (Front)'], [R ' Upper Wishbone Inboard (Rear)']}, 'Y', false);
add('RUCAI_Z', {[R ' Upper Wishbone Inboard (Front)'], [R ' Upper Wishbone Inboard (Rear)']}, 'Z', false);
add('RTL_X',   {'Rear Toe-Link Outboard', 'Rear Toe-Link Inboard'}, 'X', false);
add('RTL_Z',   {'Rear Toe-Link Outboard', 'Rear Toe-Link Inboard'}, 'Z', false);
add('RTLO_Y',  {'Rear Toe-Link Outboard'}, 'Y', false);
add('RTLI_Y',  {'Rear Toe-Link Inboard'}, 'Y', false);
    function add(name, descs, axis, isAbs)
        V(end+1) = struct('name', name, 'descs', {descs}, 'axis', axis, 'abs', isAbs);
    end
end
