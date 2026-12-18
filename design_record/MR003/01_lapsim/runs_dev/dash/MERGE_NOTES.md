# Dashboard: Aero map and Intake & exhaust pages (shadow code, 18 Nov 2026)

Everything is under `runs\_dev\dash\`. No existing file was changed. `setup.m` keeps `runs\` off the path, so nothing
here is active until it is merged or `dashLaunch` is run.

## Launch (test)
```matlab
cd C:\Users\yoges\Documents\FSAE_SimSuite; setup
addpath(fullfile(pwd, 'runs', '_dev', 'dash', 'test'))
app = dashLaunch;            % pages "Aero map" and "Intake & exhaust" in the left list
```
`dashLaunch` writes `test\MRSolveDash.m` (a copy of `app\MRSolve.m` with the patch below, new class name), runs the two
stages into `runs\_dev\dash\root` (own run records and cache) and opens the app on that root.

## Where each file goes
| Shadow file (`runs\_dev\dash\code\`) | Destination |
|---|---|
| `stageIntakeExhaust.m`, `stageAeroPackage.m` | `solveline\stages\` |
| `viewIntakeExhaust.m`, `viewAeroPackage.m` | `solveline\views\` |
| `pageIntakeExhaust.m`, `pageAero.m` | `app\pages\` |
| `vizIeLayout.m`, `vizIeMargins.m`, `vizAeroMap.m`, `vizAeroConfigs.m`, `vizAeroSide.m` | `viz\app\` |
| `MR003_aero_geometry_revA.csv` | `data\car\MR003\` (then change the default `geometryFile` in `stageAeroPackage.m`, function `inputs`) |

`test\dashStages.m`, `test\dashLaunch.m`, `test\dashSnapshots.m`, `test\MRSolveDash.m` and `root\` are test-only: do not merge.

## Patch 1: `app\MRSolve.m` (constants block, lines 19-23)
Replace
```matlab
    PAGES = {'Runs', 'Car', 'Corners', 'Setup', 'Mass', 'Aero', 'Lap', 'Structure', 'Robustness', 'Revisions', 'Export'}
    TITLES = {'Runs / jobs', 'Car / spec', 'Corners & kinematics', 'Setup', 'Mass & layout', 'Aero map', ...
        'Lap & events', 'Structure', 'Robustness', 'Revisions', 'Export / CAD'}
    MILESTONE = {'M1', 'M2', 'M3', 'M6', 'M5', 'M6', 'M1', 'M5', 'M2', 'M4', 'M3'}   % DESIGN.md section 9
    IMPLEMENTED = {'Runs', 'Mass', 'Lap', 'Robustness'}
```
with
```matlab
    PAGES = {'Runs', 'Car', 'Corners', 'Setup', 'Mass', 'Aero', 'IntakeExhaust', 'Lap', 'Structure', 'Robustness', 'Revisions', 'Export'}
    TITLES = {'Runs / jobs', 'Car / spec', 'Corners & kinematics', 'Setup', 'Mass & layout', 'Aero map', 'Intake & exhaust', ...
        'Lap & events', 'Structure', 'Robustness', 'Revisions', 'Export / CAD'}
    MILESTONE = {'M1', 'M2', 'M3', 'M6', 'M5', 'M6', 'M6', 'M1', 'M5', 'M2', 'M4', 'M3'}   % DESIGN.md section 9
    IMPLEMENTED = {'Runs', 'Mass', 'Aero', 'IntakeExhaust', 'Lap', 'Robustness'}
```
(`dashLaunch` applies exactly these four replacements and errors if `MRSolve.m` no longer matches.)

## Patch 2: `solveline\stageViews.m` (the `reg = struct(...)` statement)
Change the last row's ending `{{@viewSensitivities, 1}});` to `{{@viewSensitivities, 1}}, ...` and add
```matlab
    'aeroPackage', {{@viewAeroPackage, 1}}, ...        % 18 Nov 2026: map family, scored configurations, side sketch (Aero map page)
    'intakeExhaust', {{@viewIntakeExhaust, 1}});       % 18 Nov 2026: capsules vs frame and rules (Intake & exhaust page)
```
After this `runSolveline` writes the view files itself and `RunStore.view` can rebuild them; step 3 of `dashLaunch` is then not needed.

## Patch 3: `solveline\solvelineStages.m` (case 'evaluate', after the 'sensitivities' row)
```matlab
             'aeroPackage',   'Aero package (map family, scored configurations)', 'E', 'stageAeroPackage', 16
             'intakeExhaust', 'Intake + exhaust intent (capsules vs frame, rules)', 'E', 'stageIntakeExhaust', 16
```
(move the closing `}];` to the new last row). Putting them in 'evaluate' and the step number 16 are my choice: the
stages need no upstream stage, they only read files. The MRSolve owner may prefer another solveline.

## Things to decide at merge
- The stages read shadow locations by default (`runs\_dev\frame2\r6_inputs.mat`, `ie_revG_plenum.mat`,
  `MR003_frame_r6_skeleton.csv`, `r6_final_clear.mat`, `runs\_dev\aero_revA\...`). Every path is a stage option; change
  the defaults when frame r6 and aero rev A are promoted to `data\car\MR003\`.
- The run was made with a spec struct `id = 'MR003A'` (the id used by `score_MR003A_estimate.txt`); there is no
  `car\specs\MR003A.m` yet. Both stages accept a spec name or a struct.
- `tests\app\test_app_shell.m` visits every page with a fixture run that has no 'aeroPackage' / 'intakeExhaust' stage:
  both pages then show "Stage ...: unknown-stage" as a note and raise no error (same pattern as `pageMass`). Not run here.
- `tests\app\test_viz_readonly.m` was not run; its denylist words were scanned on the nine page / viz / view files (none found).
- Run B is not compared on either page.

## Checks made
- Frame margins recomputed in `stageIntakeExhaust` equal the frame workstream's stored table
  (`runs\_dev\frame2\r6_final_clear.mat`, 86 members compared, largest difference 0.00 mm at one decimal).
- Static full FW90 M/M values from the map file: ClA 5.799, CdA 1.613, CoP 0.447 at ride heights 35 / 45 mm.
- Plenum rev G hull: 122 x 170 x 380 mm along its own axes, 7.88 L gross.

## Known limits
- Surface-envelope depth on the page is the perpendicular distance of the capsule surface inside the plane main-hoop top
  (1218.1, 1322.5) to rear-post top (1720.0, 735.6): plenum 164.6, throttle 121.2, filter spigot 113.3, filter 126.1 mm.
  The brief's 253 / 211 / 196 / 224 mm are the vertical drop of the capsule axis below that plane minus the radius
  (reproduced by hand); both readings pass.
- The side sketch draws each wing only as its X extent at its lowest point. Wing top edges, aerofoil shapes and the rear
  wing span are not in any source this session could read, so they are not drawn. The front wing leading edge is taken
  as trailing edge minus chord.
- The T 8.2 limit lines are the numbers coded in `aero\designAero.m` lines 96-99, with the loaded tyre radius from the
  skeleton (255.8 mm). The rule text itself was not read.
- Engine silhouette is the convex hull of the engine cloud (context only).
- Tuning-intent text is not shown (the rev F / rev G documents could not be read from this session).
- `score_MR003A_estimate.txt` (frame variants B / C / D) is not on the Aero page.
- In a hidden window the shell's page panel keeps the size it had before the first layout pass; `dashSnapshots` fits it
  to its host before exporting. Whether a visible window needs this was not tested (no display in the batch session).
