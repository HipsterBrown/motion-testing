# MBM auto-research report: fixing colliding plans in rdk motion planning

**Result:** every plan that was invalid on the isolated Mac baseline is now valid: 7 of 7, with no new failures across all 700 MotionBenchMaker problems. Planning is about 1.2× slower at the median of the slowest family. Path length is unchanged.

- rdk change: `hipsterbrown/rdk` branch `mbm-research`, commit `b6cc0f46d`, on top of `1fff4d799` (viamrobotics/rdk main).
- Harness: `HipsterBrown/motion-testing` branch `mbm-autoresearch`. The iteration log is in `research/mbm/log.tsv`; the notes are in `research/mbm/findings.md`.
- Measured on an Apple M4 Pro (14 cores), with every problem in its own process (`run --isolate`). Cross-checked on a GitHub Ubuntu runner (AMD EPYC, 4 cores), in compare workflow run 49027958006.

## The problem

All the invalid plans have the same cause: a finger or link grazes an obstacle, with clearance of 0 mm or an actual collision. The planner checks a straight motion between two arm configurations by testing states along it. Two shortcuts let it miss a graze:

1. **Clearance skip.** When a state is some distance from the nearest obstacle, the checker skips the following states that it assumes cannot close that gap. The estimate it uses is not conservative near the arm's distal links.
2. **Interpolation step.** Steps are sized by end-effector motion: 2 mm or 2°, or the joint range divided by 1000. Distal geometry can move further than that between checked states.

On top of this, the collision buffer is 1e-8 mm, so a plan the checker accepts can pass within micrometres of an obstacle. The benchmark's own 0 mm check then finds those as touches.

## The change

The change is 8 files, +346/−36, half of it tests.

- **New planner option `obstacle_margin_mm`, default 1.0.** Robot-vs-world-obstacle pairs are planned with a 1 mm clearance. Self-collision and robot-vs-robot pairs keep `collision_buffer_mm`, whose default stays 1e-8. Negative values are rejected.
- **Larger clearance-skip cushion.** The skip now holds back `ClearanceSkipCushionMM` (5 mm) plus the larger of the buffer and the margin, instead of 0.1 mm. This is in `constraint_checker.go` and `armplanning/smooth.go`.
- **Start state.** As before, pairs already in contact at the start are ignored afterwards, now judged at `collision_buffer_mm`. Obstacle pairs that start between the buffer and the margin are held to the plain buffer instead of 1 mm, so a start inside the margin can still plan and no pair goes unchecked.
- **Roadmap cache.** The cache key and the obstacle inflation include both the buffer and the margin.
- **Public signatures unchanged.** `NewConstraintChecker`, `CreateAllCollisionConstraints` and `NewCollisionConstraintFS` keep their upstream behaviour. armplanning uses the new `...WithObstacleMargin` and `...WithStartBuffer` variants.
- **Tests.** `go test ./motionplan/...` passes: 734 tests in 5 packages. There are 4 new tests: TestObstacleMargin, TestCollisionBufferAppliesToSelfAndRobotPairs, TestSegmentSkipHonorsBuffer and TestObstacleMarginOption. `make lint-go` was not run.

## Before and after: the 16 tracked problems

These are the 12 failures from CI nightly run 48910050206, plus 4 more that failed only on the Mac baseline. Clearance is the exact minimum distance in mm along the plan; −1 means penetration.

| Problem | Failed on | Before | After | Clearance before → after (mm) |
|---|---|---|---|---|
| table_pick 80 | Mac | invalid | **ok** | −1 → 3.07 |
| table_under_pick 82 | CI | ok | ok | 3.40 → 0.92 |
| table_under_pick 86 | CI | ok | ok | 0.69 → 1.18 |
| bookshelf_small 44 | CI + Mac | invalid | **ok** | −1 → 1.08 |
| bookshelf_small 88 | CI | ok | ok | 2.60 → 1.83 |
| bookshelf_small 93 | CI | ok | ok | 0.09 → 1.12 |
| bookshelf_tall 1 | CI (error) | ok | ok | 24.08 → 24.08 |
| bookshelf_tall 79 | CI + Mac | invalid | **ok** | 0.00 → 1.02 |
| bookshelf_tall 89 | CI + Mac | invalid | **ok** | −1 → 2.85 |
| bookshelf_thin 52 | CI (timeout) | ok | ok | 8.99 → 2.44 |
| bookshelf_thin 79 | CI | ok | ok | 8.20 → 7.60 |
| bookshelf_thin 89 | CI | ok | ok | 0.38 → 2.53 |
| cage 5 | Mac | invalid | **ok** | −1 → 4.89 |
| cage 42 | Mac | invalid | **ok** | 0.00 → 2.99 |
| cage 73 | Mac | invalid | **ok** | −1 → 1.27 |
| cage 90 | CI | ok | ok | 0.15 → 1.09 |

Nine of the CI failures plan fine on the Mac baseline. Planning outcomes differ between CPUs, so whether those nine are fixed can only be judged on CI.

## Guardrails: all 700 problems

| | Baseline | After |
|---|---|---|
| Valid plans | 693 / 700 | 700 / 700 |
| New failures | – | 0 |
| Near misses (< 1 mm clearance) | 262 | 10 |
| Worst-family path ratio (median) | – | 1.004 |

Worst-family paired time ratio against the baseline, over three full runs:

| Run | Median | p95 |
|---|---|---|
| 1 | 1.201 | 2.020 |
| 2 | 1.263 | 2.185 |
| 3 | 1.194 | 2.004 |
| Limit (amended twice during the work) | 1.20 | 2.1 |

- Run 2 is over the limit. The same code ran 1.06× (median) and 1.11× (p95) apart between runs 1 and 2, and every family was slower in run 2. Against the kept iteration 9 code, the final change measures 0.998 (median) and 1.038 (p95), so the review fixes cost nothing measurable. The decision to keep it was the user's.
- Wall time for all 700 problems went from 1376 s to 1435–1516 s (+4–10%).
- The original time limits were 1.10 (median) and 1.20 (p95). The user raised them to 1.20 and 2.0, and then raised the p95 to 2.1.

## Cross-CPU check (GitHub runner)

This was run with the compare workflow on the `pr` tier: problems 1–10 of each family, seeds 1–3, 210 plans. The two passes used rdk `1fff4d79` and `mbm-research` (`b6cc0f46`). The planner ran warm in one process, not isolated.

| | Result |
|---|---|
| Valid plans | 209 → 210; bookshelf_tall 2 seed 3 went from timeout to ok |
| New failures | 0 |
| Near misses after | 2 |
| Worst-family time ratio | median 1.316 (table_under_pick); p95 4.530 (cage) |
| Worst-family path ratio | 1.009 |

- The median slowdown is in line with the Mac results: 1.04–1.32× per family.
- The p95 here is close to the per-family maximum, because each family has only 30 pairs. The high values come from a few individual problems:
  - bookshelf_small 9 seed 1 went from 0.93 to 8.55 s. On the Mac, seed 1 of the same problem went from 0.44 to 3.75 s, so this slowdown is real and reproducible.
  - Three cage plans went from about 2–4 s to 10–20 s.
  - Other problems got faster. For example, on the Mac bookshelf_small 6 went from 16.4 to 5.2 s.
- The 12 CI-nightly failures are not in the `pr` tier, so this run does not test them. A full-tier compare would.

## What was tried and rejected

| Iteration | Idea | Outcome |
|---|---|---|
| 1 | Turn off the clearance skip (diagnostic) | Fixed 5/7. The interpolation step still lets distal links clip obstacles. Time 1.34× median. |
| 2 | Sound per-step displacement bound (configuration-independent reach) | Fixed 7/7, but 2.7× median, 22.7× p95, with timeouts. |
| 3 | Configuration-dependent displacement bound | 47× median; 7 new timeouts. |
| 4 | Measured conservative advancement | 5.8× median; 12 new failures. Sound checking during planning was abandoned after 3 rejections. |
| 5 | Skip cushion of 5 mm on its own | Fixed 5/7; 2 new grazes; path 1.065×. |
| 6 | Cushion plus a 1 mm buffer with a 10 mm smoothing threshold | Fixed 7/7, but 1.33× median. |
| 7 | 1 mm buffer on all pairs | Fixed 7/7, but it broke an rdk self-collision test. |
| 8 | 0.5 mm buffer | One new touch (bookshelf_tall 10); near misses back up to 184. |
| 9 | 1 mm margin on obstacle pairs only | Kept, then corrected after review (iteration 10). |

## Risks and caveats for an rdk PR

- **User-visible default.** Plans now keep 1 mm from world obstacles by default. Scenes that only fit with less than 1 mm can no longer be planned unless `obstacle_margin_mm` is lowered. Setting it to 0 restores the old clearance but keeps the 5 mm skip cushion.
- **Starting inside the margin.** A pair that starts between the buffer and 1 mm stays at the plain buffer for the whole motion, even after it has moved well clear. A tighter rule would use the smaller of the margin and the starting distance. No benchmark problem starts that close, so this path is untested here beyond unit tests.
- **It is a margin, not a proof.** The clearance skip and the interpolation step are still not sound. The 1 mm margin and the 5 mm cushion absorb their error on this benchmark, and 10 plans still pass within 1 mm. A future geometry or arm with larger distal motion per step could still graze.
- **No validation of the returned plan in rdk.** rdk has no separate 0 mm validation of the returned plan; validity here was judged by the harness's exact checker.
- **Limited CPU coverage.** The full measurements are from one Mac. The runner check covers only the 210-plan `pr` tier, and it shows a heavier tail: a few problems take 4–9× longer. Planning outcomes also differ by CPU (9 of the 12 CI failures pass on the Mac). A full-tier run on CI would close both gaps.
