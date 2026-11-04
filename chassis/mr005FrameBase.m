function B = mr005FrameBase()
%MR005FRAMEBASE The MR005 station base (4 Nov 2026): the MR003_REF frame (chassis/frameBaseMR003REF.m) with the team
% pedal box in the stations from the start (as dev_mr003_stage1m_pedal applied it after the MR003 search: supplier
% drawing 240 W x 330 D x 230 H, MC housing 110 D x 112 H, 20 mm envelope oversize), so the station search sees the
% bulkhead position the pedal box forces. Clearance: FS T 3.20.1 puts the pedals and MCs behind the REAR plane of the
% bulkhead and >= 25 mm behind the AIP (= the bulkhead front face, so the rear plane binds) - 0 mm + the 3 mm build
% tolerance (the 25 mm the MR003 stations used was FSAE F.8.6.3); the 20 mm envelope oversize stays.
B = frameBaseMR003REF();
B.pedalBox = struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20, 'clearance', 0 + 3);
end
