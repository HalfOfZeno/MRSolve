function base = mr005Base()
%MR005BASE The stage-1 reference car for MR005 (4 Nov 2026): the MR002E CAD car (car/carMR002Eref.m - masses are inputs
% to the station search) scored like every earlier car (rigid links, the 14400 rpm scoring redline, no launch / traction
% control), with the built-up unsprung model (mass/unsprungModel.m) in place of the 12.5 kg placeholders.
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
base = applyUnsprungModel(base);
if isfield(base, 'derived'), base = rmfield(base, 'derived'); end
end
