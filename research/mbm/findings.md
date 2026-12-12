# MBM auto-research findings

## Phase 2 (2026-12-12), rdk 1fff4d79 unchanged, Apple M4 Pro, 14 cores

- **Run history changes outcomes.** armplanning keeps an unexported in-process roadmap registry with no
  reset, so a problem's path depends on which problems ran before it in the process. Warm full-family
  runs and 12-problem set runs disagreed on 3 of 12 problems; fresh processes are bit-identical.
  Core count (4 vs 14) made no difference. All research runs use `run --isolate`.
- **Isolated baseline (base-iso):** 693/700 valid. 7 invalid, no errors or timeouts:
  table_pick 80, bookshelf_small 44, bookshelf_tall 79, bookshelf_tall 89, cage 5, cage 42, cage 73.
  Collisions are a finger or link grazing (clearance 0 or the -1 collision sentinel; rdk reports no depth).
- **A/A (base-iso vs base-iso-2):** identical outcomes; paired time ratio max median 1.006, max p95
  1.023; path ratio 1.000. `unstable.set` is empty; guardrails stay at 1.10 / 1.20 / 1.05.
- **CI vs Mac:** of the CI nightly's 12 failures only bookshelf_small 44 and bookshelf_tall 79/89 fail
  on the isolated Mac baseline. The other 9 are ok here, so on this machine they guard against
  regressions; only the 7 Mac failures can count as fixed.
- **Clearance:** median 0.4-5.3 mm per family; 20-66 near misses (<1 mm) per family; cage is tightest.
- Earlier warm (non-isolated) Mac runs, kept as evidence: invalid table_pick 80, table_under_pick 42,
  bookshelf_small 44, bookshelf_tall 31/79/89, bookshelf_thin 98.

## Iteration 1 (diagnostic): collision-check skipping disabled

- Fixes 5 of 7 Mac failures (bookshelf_small 44, bookshelf_tall 79/89, cage 5/42). So the clearance skip
  does let paths through obstacles.
- table_pick 80 and cage 73 still collide, and 4 new paths graze (box 57, bookshelf_small 54/92,
  bookshelf_thin 91) even though every interpolated state is checked. The interpolation step
  (2 mm / 2 deg of end-effector motion, or joint range/1000) lets distal geometry move far enough
  between checked states to clip an obstacle. Fix 1 must size the steps by a geometry-displacement
  bound, not only the skip.
- Cost of checking every state: paired time median up to 1.34x, p95 up to 2.32x per family. Any real
  fix must beat this.

## Iteration 2: sound per-step displacement bound (rejected, saved on rdk branch mbm-research-it2)

- Steps sized so no geometry point moves more than 2 mm per step, using a configuration-independent
  per-joint reach (sum of downstream link norms + geometry extent), and skips sized by the same bound
  (x2 for self-collision). The bound held in a 200-config property test on the UR5e.
- **Correctness hypothesis confirmed:** all 7 Mac failures fixed, including table_pick 80 and cage 73
  that survived iteration 1; no new collisions in the failing or canary sets.
- **Too slow:** canary paired time median up to 2.7x, p95 up to 22.7x; bookshelf_small 100 times out.
  The reach is far too loose (it assumes a fully stretched arm), so steps are much finer than needed.
- Next: a configuration-dependent bound (actual distance from each joint axis to downstream geometry
  at the segment start, plus what downstream joints can add over the segment).

## Iteration 3: configuration-dependent displacement bound (rejected, saved on rdk branch mbm-research-it3)

- Per-joint reach computed by forward kinematics at each chunk start (`JointReachAt`), min'd with
  iteration 2's bound. Sound in a 640-segment property test (ur5e, mimic arm, ur20).
- Step counts only fall ~20% from iteration 2 (still 6-30x the original), and the extra forward
  kinematics per segment makes it far slower: canary time median up to 47x, p95 209x, 7 new timeouts.
  Failing set: 5 fixed, bookshelf_small 44 and bookshelf_tall 79 time out.
- Conclusion: any a-priori bound over the whole segment is too pessimistic. Pay only where clearance
  is small: measure the actual geometry motion between the states being checked and subdivide only
  when it could exceed the measured clearance (iteration 4, last try for candidate 1).

## Iteration 4: measured conservative advancement (rejected, saved on rdk branch mbm-research-it4)

- Keeps the step grid; before each skip it measures how far each moving geometry actually moved
  (center + radius x rotation, x1.5) and halves the skip or bisects a step when that exceeds the clearance.
- Worse on every axis than plain canSkip=0 (iteration 1): time median 5.8x, 12 canary failures. The extra
  geometry evaluations per hop cost more than the checks they save, and the slowdown makes the planner
  time out or find different paths, some of which graze (box 57, bookshelf_small 54, cage 15).
- **Candidate 1 closed after 3 rejections.** Sound per-step checking during planning cannot fit the 1.10x
  time budget: even checking every state (iteration 1) is 1.34x. The remaining candidates move the
  cost off the planning hot path (cushion, planning margin, final-path repair).

## Iteration 5: skip cushion 0.1 -> 5 mm (rejected, closest yet; saved on rdk branch mbm-research-it5)

- Fixes the same 5 as iteration 1 (skipping into the near zone was the cause) at a fraction of the
  cost: failing-set time ~1.1x, canary median 1.12x. p95 2.26x and path 1.065 (box) still exceed limits.
- Remaining collisions are all step-coarseness grazes, the same ones iteration 1 found: table_pick 80,
  cage 73, and new on the canary box 57, bookshelf_small 54.
- Next (iteration 6, candidate 2, on top of 5): plan with a 1 mm collision buffer so states the planner
  accepts keep clearance that a coarse step cannot cross; the yardstick re-check stays at 0 mm.

## Iteration 6: plan with a 1 mm collision buffer, on top of iteration 5 (saved on rdk branch mbm-research-it6)

- **Fixes all 7 Mac failures with no new failure** in the failing or canary sets; canary near misses
  24 -> 1. A planning margin covers the step-coarseness grazes that a skip fix alone cannot.
- Rejected on time only: canary median up to 1.33x, p95 up to 2.51x. Confound: rdk derives the skip
  cushion and the smoothing close-waypoint threshold as 10x the buffer, so both jumped to 10 mm.
- Next (iteration 7): same 1 mm buffer, cushion fixed at 5 mm, smoothing threshold back to 0.1 mm.

## Iteration 7 full run and rdk tests (pending decision)

- Full run: 700/700 valid (baseline 693), no new failures, near misses 262 -> 10; time median 1.09-1.17x,
  p95 1.51-1.88x except box 2.029x (limit 2.0); path unchanged; wall time +4%.
- rdk `go test -p 1 ./motionplan/...`: `TestLinearConstraintGoalInNonWorldFrame/static_frame` fails
  ("linear with cbirrt not allowed and no direct solutions found", subgoal 5 of a linear move of an xArm6
  on a carriage). It passes with the buffer back at 1e-8 (iteration 5's changes kept), so the 1 mm
  default buffer causes it: a global margin rejects legitimate motions that pass within 1 mm of
  something. Candidate follow-up: apply the margin only to robot-vs-world-obstacle pairs.

## Kept change review (Opus) and iteration 10

- Kept c9ff045c7 (iterations 5+7+9) after the user raised p95 to 2.1. failing.set rerun: 7/7 fixed again.
- Review: no benchmark gaming; but (1) safety: the start-state ignore list was computed with the 1 mm
  margin, so a robot-obstacle pair within 1 mm at the start would never be checked again; (2) an
  explicit `collision_buffer_mm` silently stopped applying to self/robot pairs; (3) the roadmap cache
  key ignores the buffer; plus leftover markers, a dead field, stale comments.
  Note: rdk has no separate 0 mm validation of the returned plan; the 0 mm check is the harness's.
- Confirmation runs stopped; iteration 10 fixes these: `collision_buffer_mm` back to 1e-8 for all pairs,
  new `obstacle_margin_mm` (default 1.0, obstacle pairs only), start-state ignore list at the old buffer.
  Full run + confirmations restart after it.

## Iteration 10 re-review (Opus, read-only): approved

- Upstream signatures of NewConstraintChecker / CreateAllCollisionConstraints / NewCollisionConstraintFS
  restored (margin 0); armplanning uses new ...WithObstacleMargin / ...WithStartBuffer variants.
- Skip cushion = ClearanceSkipCushionMM (5) + max(buffer, margin); guarded by TestSegmentSkipHonorsBuffer.
- Start pairs between the buffer and the margin are checked at the plain buffer, obstacle pairs only;
  no pair loses checking. Must-fix list empty.
- Design caveat for the PR text: such a pair stays at the plain buffer for the whole motion, even after
  it clears the margin (alternative: min(margin, start distance)).

## Iteration 10 confirmation runs: kept (rdk b6cc0f46d)

- All 7 fixes hold in the failing-set run and in all three full runs; 700/700 valid, 0 new failures,
  near misses 262 -> 10, path ratio 1.004.
- Worst-family time vs baseline: run 1 1.201 / 2.020, run 2 1.263 / 2.185, run 3 1.194 / 2.004
  (median / p95). A first run 3 was discarded: it overlapped a scorer run that pushed load to ~50.
- Noise: the same iteration 10 code run 1 vs run 2 differs by up to 1.060 / 1.112; the baseline A/A
  pair by 1.006 / 1.023, so run-to-run variation on this machine is not constant.
- Iteration 10 vs iteration 9 (same 700 problems): median 0.96-1.00, p95 <= 1.038, path 1.000.
  The review fixes cost nothing measurable.
- None of the 700 problems start with an obstacle pair within 1 mm, so the start-pair re-check never
  runs on this benchmark; its only cost is one extra start-state check per planning segment.
- Run 2 exceeds the median 1.20 / p95 2.1 guardrail; the user chose to keep iteration 10 given the
  iteration 9 comparison.
