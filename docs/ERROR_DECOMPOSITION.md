# Where the 8.73 mm placement error comes from

## Dataset and verification

All 512 improved RGB + IR scenes (seeds 23000–23511) were replayed with
evaluation-only instrumentation. Every final XY error matched the previously
recorded result to within 1e-9 mm. No control, sensor or physics parameter was
changed. There are 326 placements within 10 mm and 186 beyond 10 mm (36.33%).
All 512 still satisfy the independent transfer-support/settling criteria.

We now record the source estimate/true centre, desired joint solutions' forward
kinematics, measured tool pose, and block pose before closing, after closing and
immediately before release. These truth measurements never enter the controller.

## Additive error accounting

Each value below is a signed projection onto that trial's final error direction,
then averaged across the group. Positive values worsen that miss; negative values
cancel part of it. These contributions sum to mean final distance (up to rounding).
They are **not independent causal percentages**, nor scalar component magnitudes.
Different decompositions or interventions can redistribute interacting effects.

| Contribution (mm) | All 512 | Within 10 mm (326) | Beyond 10 mm (186) |
|---|---:|---:|---:|
| Perception: source + destination | +5.629 | +4.103 | +8.303 |
| Numerical IK: pickup + release | -0.006 | -0.005 | -0.009 |
| Physical arm tracking | +0.448 | +0.323 | +0.665 |
| Block movement during closure | -0.535 | -0.633 | -0.363 |
| Within-gripper motion during transport | +3.053 | +3.001 | +3.143 |
| Opening and settling | +0.133 | +0.101 | +0.190 |
| Reference rotation / pregrasp motion | +0.009 | +0.002 | +0.022 |
| **Final distance** | **8.730** | **6.892** | **11.952** |

![Mean signed error contributions for all trials and for placements within and beyond 10 mm](../evidence/error_decomposition/contributions.png)

The large-miss group differs most in perception: 8.30 versus 4.10 mm projected
contribution. Transport contributes about 3 mm in both groups (3.14 versus 3.00).
Thus perception accounts for 4.20 mm of the observed 5.06 mm difference between
group means. Because groups are selected by final error, this descriptive
comparison is not itself a causal experiment.

Across all scenes, the perception term separates into 3.796 mm from destination
mapping and 1.833 mm from source localization carried through the grasp. For the
large-miss group these become 4.723 and 3.580 mm. A source offset is therefore not
being mistakenly counted again as unexplained grasp slip.

Numerical IK is small: mean XY residual magnitudes at pickup and release are
0.075 and 0.108 mm. Its near-zero signed contribution does not mean mathematically
perfect IK. Physical tracking is separate: real joints do not exactly reach the
kinematic solution because of the simulated actuation, load and backlash.

Closure moves the block by a mean planar magnitude of 4.561 mm in the transported
gripper frame, yet has a negative mean projection (-0.535 mm): it often partially
centres the initially misaligned grasp. Eliminating all closure movement would
not necessarily help. Transport's planar magnitude averages 3.355 mm, with
+3.053 mm projected contribution. The block also moves an additional 18.723 mm
downward on average in gripper coordinates between closure and release. That
vertical displacement is separate from the reported final **planar** error.
The transport term includes relative movement through lifting, carrying and
lowering; it is not a uniquely identified friction coefficient or slip mechanism.

Opening/settling adds only 0.133 mm projected error (0.193 mm mean planar movement)
after the increased-clearance release. It is not the largest remaining problem.

## Is the perception error caused by IR noise or image geometry?

As an additional geometric diagnostic, we reproject the **same observed camera
rays** onto the true horizontal source/destination planes. This uses oracle
heights only for analysis; it does not rerun the controller with perfect sensors.
The overhead camera pose is fixed across these 512 scenes. The remaining
image terms include outline/centroid extraction, finite resolution, surface
silhouettes and the image-noise effects; they do not isolate those individually.

| Perception subterm | Mean signed projection (mm) | Mean vector magnitude (mm) |
|---|---:|---:|
| destination image | +3.793 | 3.854 |
| destination range | +0.003 | 0.136 |
| source image | +1.827 | 4.934 |
| source range | +0.005 | 0.151 |

Under the current assumed 1.5 mm IR noise, most residual perception error survives
perfect-plane reprojection. The near-zero signed plane-noise means can involve
cancellation, so the nonzero vector magnitudes are also shown. This finding does
not imply that IR is unnecessary: without it the baseline assumes the wrong
surface heights. It also cannot predict the result under unmeasured real noise.

The benchmark renders at 320×240, not the native viewer's resolution. With the
fixed calibration, one tabletop pixel spans roughly 4.6–4.7 mm over the height
range. Subpixel estimators can do better than one pixel; this is a scale estimate,
not a claim that every localization error equals one pixel. The current block
estimator projects the centroid of the entire coloured silhouette onto an
assumed top-face plane, which is a candidate source of bias when side faces are
visible. An isolated resolution/estimator ablation is needed to establish how
much each mechanism contributes.

## What to improve next, and how to test it

1. **Image geometry first.** Compare 320×240 and 640×480 on identical scenes;
   use subpixel fitted tabletop edges/corners and test fitting the known block
   geometry rather than projecting the entire coloured silhouette centroid onto
   the top plane. Measure source and destination errors separately. Hold noise
   assumptions explicit when changing resolution.
2. **Observe the held block.** Take a fresh visual estimate after lift and before
   release; correct the requested tool target for measured block-in-gripper pose.
   Ground-truth block coordinates must remain confined to scoring. Investigate
   physical gripping force/trajectory separately while retaining realistic limits.
3. **Treat numerical IK as a lower priority.** Its residual is already small.
   Physical tracking compensation is a separate experiment and should not be
   presented as an improvement to the numerical solver.
4. **Use new seeds and targets.** Freeze the changes before evaluation, preserve
   failed transfers in the denominator and report fraction within 5/10 mm,
   p95, transfer rate and runtime. Do not subtract one dataset-fitted constant
   offset and call it a general solution.

No precision-controller changes have been made in this diagnostic pass. No
arithmetic subtraction of a component is reported as an achievable new success
rate. A causal intervention needs another physical rollout because contact and
other errors can change together.

## Exact construction

For final XY error E, the coarse identity is:

`E = destination_map_error + release_IK_residual + release_tracking_error + block_minus_tool_before_opening + opening_to_settling_motion`.

The gripper term is expanded in the gripper frame into source localization,
pickup IK/tracking, the known 8 mm grasp reference, pregrasp block movement,
closure movement and subsequent transport movement. Relative vectors are rotated
from pickup into the actual release-tool frame before comparing them. This avoids
calling a rigid change in wrist orientation “slip”. Every vector is then expressed
in true destination-local XY millimetres.

For each component C, its additive scalar is `dot(C, E / norm(E))`. Component
**magnitudes** are retained separately in JSON; their sum is not mean final error.
The maximum vector closure residual across all 512 scenes was below 1e-12 mm.
These identities do not constitute independently calibrated causal effects.

## Files and reproduction

- `tools/decompose_error.py` replays and checks against the original improved
  benchmark's local `results/ablation_improved_512/trials.jsonl`.
- `results/error_decomposition_512/trials.jsonl` contains complete diagnostic
  poses and per-trial vector terms; its source snapshots/manifest record the run.
- `evidence/error_decomposition/summary.json` and `per_trial.csv` retain the
  accounting and the perfect-plane reprojection summary.
- `tests/test_error_accounting.py` checks cancellation and rotation of source
  offsets with synthetic known geometry. At the time of this analysis, 26 tests
  passed. The current release passes 33 tests.

```sh
python tools/decompose_error.py --trials 512 --seed 23000 --workers 8 --output results/new_decomposition
```

Use a fresh output directory. The full observed run can be summarized again by
importing `summarize` from the tool; `split_perception` computes the additional
oracle-plane terms for a row and the known fixed camera origin. The source at
run startup is retained locally; the later analysis helper is identified by its
hash in the evidence summary.

The assumed distance-noise model was not calibrated against physical hardware.
