# Paired tabletop reconstruction and transfer benchmark

For the newer image-localization results and a further 64 previously unused scenes, see [VISION_REFINEMENT.md](VISION_REFINEMENT.md). The tables below retain the previous controller comparisons.

For the subsequent diagnostic replay of the same 512 IR rollouts, see
[the error decomposition](ERROR_DECOMPOSITION.md). This analysis reproduces the
8.73 mm result; it does not claim an additional accuracy improvement.

## Correction to the first evaluation

The earlier 52.9% RGB-only and 52.0% RGB + IR transfer rates are **withdrawn**.
The benchmark modified static table geometry after MuJoCo model compilation.
The collision bounding-volume hierarchy still described the original 200 mm
tabletops. Blocks on raised tables consequently had incorrect, intermittent
contact and failed the settling/support checks, even without arm movement.
`mj_forward` did not rebuild those static bounds.

Tabletop and support heights are now set in XML **before compilation**, and blocks
start at the resulting surface height. A regression test drops a block on tables
at 185, 207 and 215 mm and checks stable height, velocity and direct support.
The original bad logs remain locally under `results/ablation_512`; they are not
valid evidence for either the robot's reliability or the value of IR.

## What changed after repairing the benchmark

The corrected baseline retains the original controller and perception. The
improved version changes only the following parts of the operating algorithm:

- The tabletop hue mask includes reddish warm tints. Seven original scenes lost
  a complete outline under the randomized material/illumination conditions.
- If the coarse nine-position IR candidate grid cannot supply four safe,
  reachable, spread-out points, a denser grid is searched. This resolves crowded
  layouts while retaining **four measured positions per table**.
- IK convergence tightens from 3 mm to 0.5 mm in position, and from 0.04 to 0.01
  in rotation-matrix norm. This is solver tolerance, not achieved physical accuracy.
- Release clearance increases from 8 to 30 mm above the estimated block-centre
  resting height. Diagnostic traces show downward motion within the compliant
  jaws during transport; descending to the old reference can then drag the block
  sideways on the tabletop. The higher release reduces that interaction and
  retains the existing two-second release dwell.

Friction, masses, contact stiffness, actuator gains/limits, backlash, sensor
noise and transfer scoring were not changed. No true block or tabletop
coordinates are passed to the planner. Stage traces contain ground truth for
diagnosis only. The four operating changes were evaluated together; the table
does not isolate each change's individual contribution.

## Paired results: seeds 23000–23511

Each row contains 512 identical paired scenes, **one commanded transfer per
method per scene**: 1,024 rollouts per controller version. Errors are planar block
centre distances from the requested true-table coordinate, in millimetres.

| Version | RGB-only transfer | RGB + IR transfer | RGB error mean ± SD | IR error mean ± SD | RGB p95 | IR p95 |
|---|---:|---:|---:|---:|---:|---:|
| Corrected original controller | 424/512 (82.8%) | 500/512 (97.7%) | 11.64 ± 3.52 | 11.13 ± 2.85 | 17.51 | 15.70 |
| Improved controller | 419/512 (81.8%) | 512/512 (100.0%) | 9.20 ± 3.64 | 8.73 ± 3.03 | 15.63 | 13.63 |

Error statistics include verified transfers only; rates include every attempt.
With IR, verified placements within 10 mm increased from
**35.5% to 63.7% of all attempts**.
The improved RGB baseline achieved 49.2% within 10 mm.
For the 500 scenes where both controller versions succeeded with IR,
new-minus-original error averaged **-2.40 mm**
(95% paired percentile-bootstrap interval -2.50 to
-2.30 mm; 10,000 seed-pair resamples).

In the improved camera-versus-IR ablation, IR's transfer-rate advantage is
18.16 percentage points (95% paired-bootstrap
interval 14.84 to
21.48). Among the
419 jointly successful scenes, IR-minus-camera error is
-0.65 mm (95% interval
-0.80 to
-0.51).
Mean completed mapping time is 1.08 s for RGB alone
and 28.57 s for RGB + IR.

### Failure breakdown

| Observed stopping stage | Original RGB | Original IR | Improved RGB | Improved IR |
|---|---:|---:|---:|---:|
| Tabletop detection/localization | 7 | 7 | 0 | 0 |
| IR probe planning/mapping | 0 | 5 | 0 | 0 |
| Grasp acquisition | 81 | 0 | 93 | 0 |
| Post-lift contact lost | 0 | 0 | 0 | 0 |
| IK rejection | 0 | 0 | 0 | 0 |
| Placement not verified | 0 | 0 | 0 | 0 |
| Motion/timeout | 0 | 0 | 0 | 0 |

The RGB baseline assumes both planes are at 200 mm; source-height mismatch can
put the closing jaws against the tabletop instead of the block. Grasp failures
remain failures and are not bypassed. This is a comparison against a fixed-height
RGB baseline, not against every possible monocular reconstruction method.
All 93 improved RGB-only failures recorded finger–source-table contact during
the grasp checks; their actual source heights were 207.65–214.93 mm.

The changes do **not** improve RGB-only transfer reliability: its count drops
from 424 to 419, although its successful placements become more accurate.
Tighter IK tolerance does not correct the baseline's wrong surface-height
assumption. The reliability improvement reported here applies to RGB + IR.

## New seeds and native-step cross-check

The first 32 original scenes were used for development, and original failure
cases were inspected. The full 512-scene rerun is therefore a paired regression
study, not a wholly unseen test set. An additional 64 seeds, 33000–33063, were
run after choosing the changes, without further tuning:

| New-seed set | RGB-only transfer | RGB + IR transfer | RGB error mean ± SD | IR error mean ± SD | RGB p95 | IR p95 |
|---|---:|---:|---:|---:|---:|---:|
| 64 additional scenes | 47/64 (73.4%) | 64/64 (100.0%) | 9.86 ± 3.25 | 9.25 ± 3.08 | 14.62 | 13.45 |

Eight original scenes (23000–23007, both methods) were also rerun with actuation
and contact history updated at every native 0.5 ms step using `Engine.step`.
All 16/16 outcomes agreed with the faster runner.
Across 14 jointly successful rollouts, the maximum absolute difference
in reported placement error was 0.496 mm. This small cross-check does
not establish equivalence for every seed or physical regime.

## Conditions, scoring and limits

- There is **one wrist IR sensor**, sampled at four spaced positions per tabletop
  (eight total), with five noisy returns per position. It is not four physical
  sensors. RGB-only uses the same camera image and a nominal horizontal plane.
- Every method pair shares the initial state and noisy RGB image. The requested
  colour cycles through red/green/blue; all three blocks are present. The target
  is always destination-local (185, 125) mm. These are not three-block episodes
  or a sweep of the whole reachable target area.
- Randomization covers table dimensions, block XY/yaw, independent table heights
  in 185–215 mm, within-class colour tints, synthetic brightness gain and a
  horizontal illumination gradient. Height draws reuse the layout seed, so
  height and some dimension draws are correlated.
- Gaussian IR noise has a 1.5 mm standard deviation, matching the model's stated
  range noise. RGB channels receive Gaussian noise of 2 intensity counts before
  clipping/quantization. Neither distribution is calibrated against hardware.
- The CPU ray-colour renderer does not simulate shadows, exposure or realistic
  optical effects. Camera calibration and block height are known. Initial RGB
  is cached during each rollout; live IR returns are refreshed while probing.
- The fast runner keeps native 0.5 ms physics, holds actuation in 10 ms batches,
  and samples contact at batch ends. Both methods use the same dynamics.
- Success still requires direct destination support, the entire oriented block
  footprint inside the table, and at least 250 ms below 5 mm/s translational and
  0.1 rad/s angular speed. Accuracy within 10 mm is reported separately.
- Observed failure stages are not automatically unique causal diagnoses.
  Continued within-gripper motion need not trigger the binary post-lift contact
  check. The improved release reduces a consequence of slip; it does not solve
  slip or provide closed-loop placement correction.
- Perfect observed transfer counts do not imply a true 100% reliability rate.
  Several-millimetre error remains. Hardware transfer, difficult lighting,
  camera-calibration error, different objects and varied targets are unproven.

## Reproduce and inspect

From the repository root, using the Python environment with MuJoCo/OpenCV:

```sh
python tools/benchmark.py --trials 512 --seed 23000 --workers 6 --output results/reproduce_512
python tools/benchmark.py --trials 64 --seed 33000 --workers 4 --output results/reproduce_holdout
python tools/benchmark.py --trials 8 --seed 23000 --workers 2 --native --output results/reproduce_native
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
```

Use fresh output directories. Each run records `trials.jsonl`, `summary.json`,
a `manifest.json` with settings/version/source hashes, and source snapshots.
The completed runs are under `results/ablation_compiled_heights_512`,
`results/ablation_improved_512`, `results/ablation_improved_holdout_64` and
`results/ablation_improved_native_8`. Results remain local and ignored by Git.
The corrected baseline's source snapshot was reconstructed from saved pre-change
files; its `source_record.json` explicitly records that provenance. The improved
runs captured their sources at startup; later source formatting is not a
behavioural change.

Compact results and improved-run manifests are retained in
[evidence/benchmark_improvement](../evidence/benchmark_improvement/).
The code retains the three-module runtime package and one MJCF model.
