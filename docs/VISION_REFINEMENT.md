# Image-based localization refinement

## What changed

The perception module now fits straight lines to the central portions of each
observed tabletop edge and intersects those lines to obtain fractional-pixel
corners. A half-pixel outward correction estimates the boundary of the segmented
pixel cells, rather than treating the centres of boundary pixels as the physical
edge. Degenerate fits fall back to the original quadrilateral.

For blocks, the old detector projected the centroid of the entire coloured
silhouette onto the block's top plane. Visible side faces make this centroid
different from the projected top-face centre. The new estimator uses the known
40 × 40 × 50 mm block dimensions, an image-derived yaw estimate, camera calibration,
and the measured support plane. It iteratively matches the projected cuboid's
silhouette centroid to the observed centroid. It does not read MuJoCo block poses
or true table dimensions. Packets without contours retain the old centroid path.

Both changes are in the existing `perception.py`; the project still has three
runtime Python modules. No controller gains, release trajectory, physics,
sensor-noise parameters or camera resolution were changed in this experiment.

## Evaluation protocol

- Paired regression: seeds 23000–23511, 512 scenes, camera-only and camera + IR
  on each scene. Compared against the frozen previous 8.73 mm version.
- Additional validation: seeds 43000–43063, 64 previously unused scenes, both
  versions and both sensing methods. These seeds were not used to tune the change.
- One requested block transfer per scene, fixed destination coordinate (185, 125)
  mm, with the same table/block/appearance randomization as the earlier benchmark.
- Same 320 × 240 ray-colour images and synthetic Gaussian pixel noise (2 digital
  counts per RGB channel) and range noise (1.5 mm per reading).
- One wrist rangefinder visits four positions on each table. The camera-only
  baseline assumes a 200 mm table height; it is not a learned monocular-depth model.
- Error statistics include verified transfers only. Within-10-mm rates use all
  attempted transfers as their denominator. Transfer verification checks support,
  full footprint containment and settling independently of the scanned table map.

## Results

### Main 512-scene comparison

| Version / sensing | Verified transfers | Mean ± SD (mm) | p95 (mm) | Verified within 10 mm |
|---|---:|---:|---:|---:|
| Previous RGB only | 419/512 | 9.20 ± 3.64 | 15.63 | 252/512 (49.2%) |
| Previous RGB + IR | 512/512 | 8.73 ± 3.03 | 13.63 | 326/512 (63.7%) |
| Refined RGB only | 414/512 | 6.37 ± 2.36 | 10.77 | 385/512 (75.2%) |
| Refined RGB + IR | 511/512 | 6.15 ± 1.44 | 8.42 | 511/512 (99.8%) |

### Previously unused 64 scenes

| Version / sensing | Verified transfers | Mean ± SD (mm) | p95 (mm) | Verified within 10 mm |
|---|---:|---:|---:|---:|
| Previous RGB only | 50/64 | 9.85 ± 3.87 | 15.72 | 27/64 (42.2%) |
| Previous RGB + IR | 64/64 | 8.82 ± 3.30 | 13.91 | 42/64 (65.6%) |
| Refined RGB only | 49/64 | 6.87 ± 2.25 | 9.98 | 46/64 (71.9%) |
| Refined RGB + IR | 64/64 | 6.12 ± 1.47 | 8.24 | 64/64 (100.0%) |

### Paired improvement and failures

Among the 511 jointly successful IR transfers in the 512 regression scenes, refined-minus-previous placement error averaged **-2.57 mm** (95% paired bootstrap interval **-2.77 to -2.37 mm**, 10,000 resamples).

On the 64 new scenes, refined-minus-previous IR placement error averaged **-2.71 mm** (95% paired bootstrap interval **-3.32 to -2.11 mm**, 10,000 resamples).

- 512 scenes, RGB only: grasp_not_acquired: 97, ik: 1.
- 512 scenes, RGB + IR: ik: 1.
- 64 new scenes, RGB only: grasp_not_acquired: 15.
- 64 new scenes, RGB + IR: no failed transfers observed.

Mean 3D block-localization error at mapping completion changed from **5.01 to 0.87 mm**. This is distinct from final planar placement error: transport, physical tracking and release still affect placement.

All 33 regression tests pass, including rendered block-localization checks with a calibrated 2° camera tilt and 8 cm camera offset. The tests do not establish robustness to unknown calibration error.

[Per-trial metrics](../evidence/vision_refinement/per_trial.csv), [paired comparison](../evidence/vision_refinement/paired_comparison.json), and run summaries/manifests are retained in `evidence/vision_refinement/`. Full local logs and source snapshots remain under `results/`.


## Native-step cross-check

A further four paired scenes (43000–43003) updated actuator response and contact
history at every native physics step, instead of using the benchmark batching.
All eight transfer outcomes agreed; the largest absolute placement-error
difference among the seven jointly successful transfers was 0.517 mm. All four
IR placements remained within 10 mm. This is a limited consistency check, not a
second large-scale evaluation. Both modes use the same 0.5 ms physics timestep.

## Reach-limit regression

Seed 23348 (blue) was accepted by the previous estimator but rejected by the
refined estimator before pickup. The refined source-position error is 0.95 mm,
versus 7.74 mm previously. The corrected fixed-height approach target requires
a shoulder-to-wrist distance of 642.4 mm for the requested upright gripper pose,
while the upper arm and forearm together span 640 mm. The old biased estimate
shifted the plan inward; its eventual placement error was 14.28 mm.

This remains a failed attempt, not an excluded outlier. A future planner should
select a reachable approach height with sufficient collision clearance. The
controller was deliberately held fixed in this localization comparison.

## Limits of this result

These are simulation results with exact camera calibration, known upright cuboid
dimensions and an idealized ray-colour renderer. Synthetic brightness gradients
and pixel noise do not reproduce native rendering shadows, specular reflections,
blur, lens distortion or real camera noise. The shape correction assumes the
segmented colour region covers the visible block silhouette; occlusion or
face-dependent segmentation can violate that assumption. A general object
category would need a different shape model or additional observations.

The 512 scenes include 32 development scenes and are a regression comparison,
not an untouched test set. The additional 64 scenes provide a separate check,
but do not establish reliability across arbitrary targets or full three-block
episodes. No physical sensor measurements were collected or substituted.

## Reproduction

From the project root, in the MuJoCo environment:

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark.py --trials 512 --seed 23000 --workers 6 --output results/vision_reproduce_512
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark.py --trials 64 --seed 43000 --workers 2 --output results/vision_reproduce_fresh64
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
```

Use fresh output directories: the benchmark refuses to overwrite trial logs.
Each run records its source snapshots, hashes and noise settings in its manifest.
The previous version's fresh-seed comparison runs its frozen benchmark from
`results/ablation_improved_512/source/tools/benchmark.py`.
