# Validation and benchmark results

## Summary & Validation Scope

The vision-refined RGB + sparse-IR controller completed **511/512 transfers** on the main randomized set. Its verified placements averaged **6.15 ± 1.44 mm** error, with a **8.42 mm** 95th percentile; 511/512 attempts were within 10 mm. On 64 held-out scenes it completed **64/64**, averaging **6.12 ± 1.47 mm** with a **8.24 mm** 95th percentile. The 33 automated tests pass and the ROS 2 package builds.

These are simulation results with assumed synthetic sensor noise, not hardware-calibrated results. Each scene tests one commanded block transfer. Success requires the whole block footprint to remain on the destination table, direct support and a settled state. Error statistics use successful attempts; within-10-mm rates use all attempts.

## Benchmark Protocol & Synthetic Noise Model

The paired main evaluation uses seeds 23000–23511 (512 randomized scenes) and compares camera-only against camera + sparse wrist IR on each identical scene. The separate held-out set uses seeds 43000–43063 (64 scenes), compared against a frozen previous controller on matching scenes. Both sets randomize table heights, dimensions, block poses and appearance; the destination target is fixed at (185, 125) mm. The main 512-scene set includes 32 development scenes, so it is a regression comparison rather than a fully untouched test set.

| Input | Benchmark model |
|---|---|
| RGB camera | 320 × 240 software ray-colour image; independent Gaussian noise, σ = 2 digital counts per channel; randomized brightness and horizontal gradient |
| Wrist IR range | Gaussian noise, σ = 1.5 mm per reading; five readings median-combined at each of four measured positions on each tabletop |

The IR noise is an assumed model, not measured CA023 or other hardware behavior. The tabletop and support geometry are generated at randomized heights **before MuJoCo compiles the model**. Earlier runs changed static geometry after compilation, leaving stale collision bounds; their roughly 52% transfer rates are withdrawn and excluded from these comparisons.

The simulation does not model real lens distortion, camera blur, shadows or specular reflection in the offline ray-colour renderer; calibrated camera uncertainty; measured sensor bias or surface-dependent range variance; correlated sensor noise; real actuator backlash calibration, motor heating or wear; cable forces; gripper pad deformation and wear; or real object/surface friction variation. Existing MuJoCo contact, inertia, actuator lag and backlash parameters are simulated assumptions, not hardware measurements.

Two native-step cross-checks updated actuator response and contact history at every 0.5 ms physics step and compared against the faster batched runner. For the earlier improved controller, 16/16 rollout outcomes matched; the maximum absolute placement-error difference among 14 jointly successful rollouts was 0.496 mm. For the vision-refined controller, 8/8 rollout outcomes matched; the maximum difference among seven jointly successful rollouts was 0.517 mm.

## Sensor Ablation: Camera-Only vs. Camera + Sparse IR

On the corrected original controller, camera-only completed **424/512 (82.8%)**, while camera + sparse IR completed **500/512 (97.7%)**. After the controller improvements, camera-only completed **419/512 (81.8%)** and camera + sparse IR completed **512/512 (100%)**. The vision-refined controller completed **414/512 (80.9%)** camera-only and **511/512 (99.8%)** with IR.

All **93 camera-only failures** in the improved-controller stage were source-table grasp-contact failures caused by the unknown randomized source height while the camera-only controller assumed a fixed 200 mm plane. The refined camera-only stage has 97 grasp-contact failures plus one IK reach rejection; the additional failures are also consistent with unknown source height. Sparse IR measures each surface height and prevents that specific failure mode in almost all scenes.

## Iterative Performance Progression

The table compares the three controller versions on the same 512 scenes. Placement errors are mean ± sample standard deviation in millimetres; p95 is also in millimetres. Transfer success counts every attempted scene in its denominator.

| Version | Camera-only transfers | Camera + IR transfers | Camera + IR error mean ± SD | Camera + IR p95 | Camera + IR within 10 mm |
|---|---:|---:|---:|---:|---:|
| Corrected original | 424/512 (82.8%) | 500/512 (97.7%) | 11.13 ± 2.85 | 15.70 | 182/512 (35.5%) |
| Improved controller | 419/512 (81.8%) | 512/512 (100%) | 8.73 ± 3.03 | 13.63 | 326/512 (63.7%) |
| Vision-refined controller | 414/512 (80.9%) | 511/512 (99.8%) | **6.15 ± 1.44** | **8.42** | **511/512 (99.8%)** |

Held-out comparison, seeds 43000–43063:

| Version / sensing | Transfers | Error mean ± SD | p95 | Within 10 mm |
|---|---:|---:|---:|---:|
| Previous, camera-only | 50/64 (78.1%) | 9.85 ± 3.87 | 15.72 | 27/64 (42.2%) |
| Previous, camera + IR | 64/64 (100%) | 8.82 ± 3.30 | 13.91 | 42/64 (65.6%) |
| Vision-refined, camera-only | 49/64 (76.6%) | 6.87 ± 2.25 | 9.98 | 46/64 (71.9%) |
| Vision-refined, camera + IR | 64/64 (100%) | **6.12 ± 1.47** | **8.24** | **64/64 (100%)** |

On the 511 jointly successful main-set IR transfers, refined-minus-previous error averaged −2.57 mm (paired bootstrap 95% interval −2.77 to −2.37 mm). Across 64 held-out IR scenes, the change averaged −2.71 mm (95% interval −3.32 to −2.11 mm). The main-set failure breakdown after refinement is 97 camera-only grasp failures, one camera-only IK failure, no IR localization or grasp failures, and one IR IK failure.

## Error Decomposition

The table below comes from the 8.73 mm improved-controller stage. Each entry is the signed projection onto that trial’s final error direction, averaged over the group. These values are not independent causal percentages; negative values can cancel positive terms.

| Contribution (mm) | All 512 | Within 10 mm (326) | Beyond 10 mm (186) |
|---|---:|---:|---:|
| Perception: source + destination | +5.629 | +4.103 | +8.303 |
| Numerical IK: pickup + release | −0.006 | −0.005 | −0.009 |
| Physical arm tracking | +0.448 | +0.323 | +0.665 |
| Block movement during closure | −0.535 | −0.633 | −0.363 |
| Within-gripper motion during transport | +3.053 | +3.001 | +3.143 |
| Opening and settling | +0.133 | +0.101 | +0.190 |
| Reference rotation / pregrasp motion | +0.009 | +0.002 | +0.022 |
| **Final distance** | **8.730** | **6.892** | **11.952** |

The image-refinement stage has a measured **6.15 mm mean Euclidean placement error**. A new stage-level decomposition has not been run, so no post-refinement component means are reported here. In particular, the Euclidean norm of any component cannot be inferred from its signed projection. The existing decomposition script can capture a fresh replay, but replaying the frozen previous controller would not measure the refined controller’s stage terms.

## Known Regressions & Limitations

One of 512 vision-refined IR attempts (blue block, seed 23348) was rejected before pickup. The corrected source localization was 0.95 mm from truth, but the fixed approach height required a 642.4 mm shoulder-to-wrist distance where the arm links span at most 640 mm. The previous, biased localization happened to shift the plan inward; it attempted the pickup but placed the block 14.28 mm from the request. The refined planner needs a reachable approach-height choice with collision clearance.

After refinement, mean 3D block-localization error is 0.87 mm, compared with 6.15 mm mean planar placement error on the main set. These metrics describe different stages and do not establish what dominates the remaining error. A stage-by-stage decomposition was run only for the earlier 8.73 mm stage, not for the vision-refined controller.

The results use exact camera calibration, known cuboid dimensions and synthetic appearance/noise. They do not establish real-world transfer accuracy or reliability, or performance under calibration drift, unknown objects, varied targets or repeated three-block episodes. No claim of sim-to-real performance is made.

## Reproducibility & Automated Verification

From the repository root, in the ROS 2 Humble/MuJoCo environment:

```sh
colcon build --symlink-install --packages-select colour_sorting_arm
source install/setup.zsh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark.py --trials 512 --seed 23000 --workers 6 --output results/reproduce_512
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/benchmark.py --trials 64 --seed 43000 --workers 2 --output results/reproduce_heldout64
```

Deep dives: [benchmark protocol and progression](docs/BENCHMARK.md), [signed placement-error analysis](docs/ERROR_DECOMPOSITION.md), and [vision-refinement results](docs/VISION_REFINEMENT.md).

The test command runs 33 tests. Use fresh benchmark output paths because the runner refuses to overwrite trial logs. Full run logs, manifests, source snapshots and per-trial evidence are retained locally under `results/` and `evidence/`. The benchmark uses the same deterministic seed pairs and assumed synthetic noise specified above.
