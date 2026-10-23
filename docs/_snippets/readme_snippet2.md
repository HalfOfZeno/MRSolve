
## From the optimized corner to CAD and the build (14 Oct 2026)

Everything between "the optimizer says these hardpoints" and "someone draws, sizes and buys it" is now computed from the same `car` struct (theory guide §11):

- **Mass and inertia** — `car.mass.components` (Mass page): every lump with its position and inertia; `massProperties` derives the totals, CG, Izz / Ixx / Iyy and the unsprung masses the lap sim and the transient model use. Replace the PLACEHOLDER rows with CAD mass properties.
- **Suspension structure** — Suspension > Loads: load cases from the car's own GGV + bump / curb, member forces at the loaded pose for every case as the inner and the outer wheel, chassis pickup loads, and the lightest 4130 catalogue tube for every member at the safety factor (`suspensionStructure`).
- **Steering** — Suspension > Steering: rack length and travel, ratios, lock-to-lock turns, the hairpin as a handwheel angle, handwheel effort at the limit, the column, and the V.3.2 / F.5.7.5 / D.11.1.1.d checks (`steeringSystem`).
- **Aero** — Aero page: coefficients as a ride-height map plus the rear-wing angle, converged with the ride heights at every speed (`aero_converged`); flat by default until the team has data.
- **Driveline** — Optimizer > Driveline: the final drive as sprocket teeth with a feasible chain, on the event points (`optimizeDriveline`); the Powertrain page shows the spec (`drivelineSpec`).
- **Manufacturing outputs** — Suspension toolbar: **Drawings** (dimensioned three-view corner drawings with the tube schedule, PNG + PDF) and **Setup sheet** (springs with preload, anti-roll bar hardware, dampers, alignment, brakes, driveline, aero, tyres; .xlsx + .md).

`designReport` carries all of it (sections 9-14). Headless: `S = suspensionStructure(car); St = steeringSystem(car); [car2, r] = optimizeDriveline(car); exportDrawings(car2, folder, struct('structure', S)); setupSheet(car2)`.
