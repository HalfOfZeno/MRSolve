# cad/models — STL files for the posed-CAD viewer (viz/cad)

Drop the team's CAD here as binary or ASCII STL, **millimetres**, in the suite's hardpoint frame:
origin at the front-axle midpoint on the ground, **X rearward, Y to the left, Z up**
(export from SolidWorks with a coordinate system placed there; `cadModel(car, struct('stlFrame', 'solidworks'))`
accepts X forward / Y up / Z right and converts). Every file is optional — a primitive stand-in is built from the
hardpoints for anything missing, so the viewer works with an empty folder.

| file | body it rides on | notes |
|---|---|---|
| `chassis.stl` | sprung body | frame, floor, seat, engine cover |
| `engine.stl`, `front_wing.stl`, `rear_wing.stl` | sprung body | |
| `upright_front.stl`, `upright_rear.stl` | upright (left corner; mirrored for the right) | include the hub, brake, steering arm |
| `wheel_front.stl`, `wheel_rear.stl` | wheel (left corner) | rim + tyre, axis along Y |
| `upper_arm_front.stl`, `lower_arm_front.stl`, `upper_arm_rear.stl`, `lower_arm_rear.stl` | wishbone | pinned on its chassis axis |
| `pushrod.stl`, `bellcrank.stl`, `damper.stl` | their own links | posed between the hardpoints |

Then: `animateEvent(car, 'slalom', struct('file', 'slalom.mp4'))`, `cadKinematicSweep(car, 'rear')`, or
`H = cadViewer([], car); H.update(struct('roll_deg', 2, 'steer_deg', 10), loads)`.
