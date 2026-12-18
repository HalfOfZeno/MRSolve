# MR003-SUS-STEER-CAD-r1e: ISSUED (lead-approved 22 Nov 2026). T 2.6.4 fix with the true static camber

**Supersedes steering r1d** (MR003A_SUS_007 / MR003_steering_r1d.step): r1d is SUPERSEDED. The hardpoints are unchanged from r1d; only the tie-rod outer end differs.

**Re-solve:** the r1d sweep (SUS_007) was run at 0° camber.
- Re-run with the upright r02a cambered bore: −3.0312° [S MRSolve staticCamber0]. The wheel spin axis is tilted in the upright frame, top of the wheel inboard.
- Grid: rack ±27 × travel −25…+32.7 (dense droop band).
- Model: the clr_wheels SDF rim/tyre model [C], calibrated to the audit's exact B-rep:
  - model 4.96 vs B-rep 4.45 at the governing pose, so the model is **0.51 mm optimistic**.
  - Calibrated values = model − 0.5.

**T 2.6.4 margins, r1d cambered (rim; ≥ 5.0)**

| Part | Model | Calibrated | Pose |
|---|---|---|---|
| Tie-rod tube | 4.96 | **≈ 4.45 ✗** (B-rep 4.45) | rack −27, droop −24.8 |
| Pushrod F05C | 6.51 | ≈ 6.0 ✓ | rack −27, droop |
| Upper wishbone | 8.92 | ≈ 8.4 ✓ (was 16.8 at 0°) | rack −27, droop |
| Tie-rod outer rod end (AM-M8T) | 13.0 | ≈ 12.5 ✓ | |
| Lower wishbone / pushrod mount | 31.3 / 38.9 | ✓ | |
| Upright r02a incl. TRO clevis ears | clipped to r ≤ 153.5 about the bore [S UPR r02a] → **5.5** by construction ✓ | | |

**Where the clash is:** only on the tie-rod tube, 45–60 mm from TRO (the rim flange). It rises to > 9 mm at 40 mm and 65 mm.

**Candidates** (calibrated tube margin; turning radius limit ≤ 4.50 m at the FW corner, D 1.1.10; bump-steer RMS r1d 0.352°, ±10 % → ≤ 0.387; Ackermann r1d 9.11 %, ±10 %)

| Candidate | Tube to rim | R_fw | Bump RMS | Ackermann | Verdict |
|---|---|---|---|---|---|
| Rack stops ±26 | 5.1 | **4.60 m ✗** | 0.352 | 9.15 | fails D 1.1.10 |
| Rack stops ±25 | 5.8 | **4.75 m ✗** | 0.352 | 9.20 | fails D 1.1.10 |
| TRO dZ −2 | 5.4 | 4.46 | **0.407 (+16 %) ✗** | 8.72 | fails bump steer |
| TRO dZ −4 | 6.3 | 4.46 | **0.464 (+32 %) ✗** | 8.32 | fails |
| TRO dY −2 | 4.8 ✗ | — | — | — | not enough |
| TRO up | worse | | | | ✗ |
| **Necked outer end fitting** (recommended) | **≈ 5.8–5.9 ✓** (model 6.35) | **4.47 (unchanged)** | **0.352 (unchanged)** | **9.11 (unchanged)** | **✓ all** |

**Recommended fix (r1e):** a 4130 outer end fitting, Ø12.7 × 32 mm, 38–70 mm from TRO.
- Tapped M8 × 18 for the AM-M8T, with its jam nut (T 10.2.6).
- A Ø14.1 spigot plug-welds into the 15.875 × 0.889 tube.
- The tube is shortened to end 70 mm from TRO.

Why this one:
- No hardpoint, kinematic or rack-stop change, so the turning circle, bump steer, Ackermann and the tie-rod/wishbone gap are unchanged.
- Strength: thread-root section about 76 mm² gives about 21 MPa at the 1.63 kN design load. Buckling is unchanged (tube governs: 14.1 kN).
- Cost: one turned part per side, about +5 g.
- Pushrod (≈ 6.0) and upper wishbone (≈ 8.4) already meet the 5.5 target, so they need no action.

**Files (issued)** in susp_r2\steering_r1e\, copied to 02_cad\wip\:
- `MR003-SUS-STEER-CAD-r1e.step` / `_SW.step`: r1d with the tie-rod tubes shortened and the fittings added.
- Hardpoints: identical to r1d.
- Verification sweep: `verify_r1e.json` (tube 6.35 model).
