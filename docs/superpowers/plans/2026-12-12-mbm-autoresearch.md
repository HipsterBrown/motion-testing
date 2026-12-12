# Auto-research: make the failing MotionBenchMaker plans succeed without regressions

> **For agentic workers:** this is a research program, not a fixed implementation plan. Run the
> loop in Phase 3 until a stop condition holds. Phase 1 (harness) is ordinary implementation:
> use superpowers:test-driven-development for it. Never push to `viamrobotics/*`; never open PRs.

**Goal:** change rdk's motion planning so the 12 plans that failed the Dec 12, 2026 nightly run
(10 collide at a 0.1 degree re-check, 1 planner error, 1 timeout) succeed with collision-free paths,
while none of the other 688 problems gets worse.

**Baseline:** rdk `main` at 1fff4d79, motion-testing c040b13, nightly run
https://github.com/HipsterBrown/motion-testing/actions/runs/48910050206. Results and the failing
problem list are in the "First benchmark results" section of the doc "Motion gap analysis and
benchmark suite: Viam vs MoveIt 2"; the failing plans' requests are in the Drive folder linked
there.

**Method:** a keep-or-revert loop. Each iteration makes one small, hypothesis-driven change in an
rdk worktree, scores it on a fast fixed set, and only then on all 700 problems. A change is kept
only if it beats the current best on the objective and passes every guardrail. Everything is
logged to one TSV so the search is auditable.

---

## What we already know

| Failure | Count | Evidence | Likely cause |
| --- | ---: | --- | --- |
| Invalid path (collides at 0.1 degree re-check) | 10 | 9 of 10 are a gripper finger against a shelf, table or can; one is `panda_link6` vs a cage bar. One more flips between x86 and ARM (grazing). | Clearance-bound skipping (see below) lets both collision checks jump over states where a finger passes through a thin obstacle. |
| Planner error | 1 | bookshelf_tall 1: "smoothed path segment 1 invalid at full resolution" after 0.3 s | The same final check rejects the smoothed path and the planner returns an error instead of falling back to a path it already validated. |
| Timeout | 1 | bookshelf_thin 52: no path in 60 s | Search; unrelated to the above. Lowest priority. |

These are hypotheses until Phase 2 measures them.

### The leading hypothesis: clearance-bound skipping is unsound for distal geometry

Read in rdk at 1fff4d79. Both collision checks interpolate a segment in steps sized by
`segmentStepCount` (`motionplan/constraint_checker.go`): enough steps that the arm's frame origin
(the end effector) moves at most `Resolution` (2 mm) or rotates at most 2 degrees, and no joint
moves more than its range / 1000. Then they skip states using the clearance at the last checked
state:

- `CheckStateConstraintsAcrossSegmentFS` (`motionplan/constraint_checker.go:397-427`), used while planning:
  `canSkip = floor((clearance - cushion) / resolution)`, cushion = max(0.1 mm, 10 x
  `CollisionBufferMM`) = 0.1 mm, up to 100 states.
- `findCloseObstacleWaypoints` (`motionplan/armplanning/smooth.go:282-340`), the final
  full-resolution check after smoothing: the same skip with the same 0.1 mm threshold.

Skipping k states is safe only if no point on any robot geometry moves more than `resolution` per
step. The step count bounds the end-effector origin and joint deltas, not points on a lever arm:
a finger tip 5 to 10 cm from the flange swings further than the origin when the wrist rotates, and
mid-arm links move further than the end effector when the shoulder turns while the wrist
compensates. The comment at `constraint_checker.go:404-411` says so itself and relies on the
0.1 mm cushion to absorb it, which is too small for a 2 mm step. A thin shelf or can edge between
two checked states is then never seen. This fits every observation: fingers dominate, obstacles
are thin, the failures are grazes, and verdicts flip between CPUs.

## Candidate fixes, in the order to try them

Each is a hypothesis for one or more loop iterations. Start with the cheapest that targets the
largest group.

0. **Diagnostic, not a fix: disable skipping.** Set `canSkip` to 0 in both places. If the 10
   invalid paths disappear, the hypothesis above holds; the time cost measured here is the ceiling
   the real fixes must beat. Never kept. If some invalid paths survive, the step size itself is
   also too coarse for distal points (a 0.44 degree J1 step moves a point 0.8 m out by about 6 mm,
   three times the 2 mm resolution); then fix 1 must also size steps in `segmentStepCount` by the
   same displacement bound, not only the skip. Record which invalid paths survive in findings.md.
1. **Sound skip bound (conservative advancement).** Replace `resolution` in the `canSkip` divisor
   with a per-segment upper bound on how far any point of any robot geometry moves per step:
   sum over joints of |joint step| x (largest distance from that joint's axis to any geometry
   downstream of it), computed once per frame from its geometries. Fix it in one shared helper used
   by both checks. The clearance `CheckStateFSConstraints` returns includes self-collision
   distances, where both links move, so the skip divides by 2 x the bound. Where the helper lives:
   `SimpleModel.framesInOrder` is unexported, so either build the bound in `motionplan` from the
   existing `frameCoverTable` sphere covers (preferred: already per-link and already used by the
   checker), or add an exported helper in `referenceframe` from joint axes and downstream
   `Geometries`. The implementer reads both and records the choice in the commit message. Targets: all 10 invalid paths and the cross-CPU flip. Risk: fewer skips, so
   slower planning; the time guardrails decide.
2. **Clearance margin during planning, exact check at the end.** Plan with a small positive
   collision buffer (try 1, 2, 5 mm) so returned paths keep clearance, while the final validation
   and the re-check stay at 0 mm. Targets: near misses and the cross-CPU flip; with fix 1 alone a
   path may still pass within 0.1 mm. Risk: narrow passages (cage, bookshelf_thin, box) lose
   success or get slower.
3. **Bigger cushion.** Raise the skip cushion from 0.1 mm to a few mm. Cheap, but only shrinks
   the hole; try it if 1 is too slow, and keep it only if the re-check finds no invalid paths.
4. **Fall back instead of failing.** When the final check rejects a smoothed segment, re-smooth
   that segment less aggressively or return the unsmoothed (already validated) path for it,
   instead of erroring. Targets: bookshelf_tall 1, which may also disappear with fix 1 (the
   planning check and the final check then agree). Low regression risk.
5. **Search for bookshelf_thin 52.** Only after 0 to 4: look at why cBiRRT and the lazy PRM both
   time out (IK goal reachable? narrow passage?). May be out of scope for this program.

Out of scope: planner algorithm swaps, new IK solvers, anything outside `motionplan/` and
`referenceframe/`/`spatialmath/` collision code, and the benchmark's own definitions (the
re-check, thresholds, problem set).

---

## Workspace

- **rdk:** a separate worktree, never the user's `/Users/nick.hehr/src/rdk` working tree (it is on
  the user's own branch):
  `git -C /Users/nick.hehr/src/rdk worktree add /Users/nick.hehr/src/rdk-mbm-research -b mbm-research 1fff4d79`
- **Yardstick rdk:** a second, detached worktree that never changes:
  `git -C /Users/nick.hehr/src/rdk worktree add --detach /Users/nick.hehr/src/rdk-mbm-yardstick 1fff4d79`
- **motion-testing:** `/Users/nick.hehr/src/motion-testing`, branch `mbm-autoresearch` off `main`
  (c040b13). Never commit a `replace` in go.mod.
- **Two binaries, because scoring uses rdk's own collision checker** (`mbm/metrics.go` `newChecker`
  calls `motionplan.NewConstraintChecker`/`CheckStateFSConstraints`). If scoring were built against
  the research worktree, a change that weakens collision checking would also weaken the re-check
  and show up as "fixed". So:
  - `bin/mbm-score`: built once, after Phase 1, with
    `go mod edit -replace go.viam.com/rdk=/Users/nick.hehr/src/rdk-mbm-yardstick && go mod tidy &&
    go build -o bin/mbm-score ./cmd-mbm && git checkout go.mod go.sum`. Used for every `report`
    and `diff`. Rebuilt only if a harness bug forces it (that stops the loop; see guardrails).
  - `bin/mbm-run`: rebuilt every iteration the same way but with the replace pointing at
    `/Users/nick.hehr/src/rdk-mbm-research`. Used only for `run`. `run` records waypoints and
    timing; it does not score.
  - `bin/` is gitignored (add it if not).
- **Machine:** run every timed comparison on the same machine (the user's M4 Pro), plugged in,
  nothing else heavy running. Record CPU in every log row (the `meta.json` header already does).
- **Log:** `research/mbm/log.tsv` in motion-testing (committed), one row per iteration (see "The
  loop"). Raw results stay under `results/mbm/` (gitignored).

---

## Phase 1: harness additions (motion-testing, before any rdk change)

Small, tested additions so each iteration is cheap and its verdict is mechanical.

### Task 1.1: run an explicit problem set

`cmd-mbm run --set=<file>` plans only the listed problems. File format, one per line:
`<family> <problem> [seed]` (seed defaults to 1); `#` comments. `Run` takes a list of
`(family, problem, seed)` instead of a tier when a set is given; results still go to one JSONL per
family. Test: a two-line set produces exactly two records.

Commit two set files:
- `research/mbm/failing.set`: the 12 failing problems (the 10 invalid, bookshelf_tall 1,
  bookshelf_thin 52), plus the bookshelf_tall plan that flips between CPUs once Phase 2 finds it.
- `research/mbm/canary.set`: problems most likely to regress from the candidate fixes: for each
  family, the 5 slowest successful problems and the 5 with the longest joint paths (from Phase 2),
  about 70 problems. Chosen once from the baseline, then frozen. (Clearance is not used to rank
  them: it is the quantity the fixes change, so ranking by it would bias the canary.)

### Task 1.2: per-problem diff

`cmd-mbm diff <baseline> <candidate>` prints, per problem present in both: outcome change
(`fixed`, `new failure`, `still failing`), time ratio, joint-length ratio, and min clearance change;
then a summary line: fixed count, new-failure count, median and p95 time ratio per family, max
path-length ratio. Exit 1 if there is any new failure. Test with two hand-written results dirs.

Only problems present in both dirs are compared, so `diff baseline-mac it3-canary` compares the
canary problems. `--unstable=<file>` (same format as a set file) lists problems excluded from the
new-failure count; they are still printed, marked `unstable`.

The guardrails use paired statistics from this command, never family medians: family medians from
`Summarize` are over successful plans only, so a fix that newly solves hard problems would raise
them. Per family, over problems `ok` in both runs:
- **time ratio:** median and p95 of per-problem `candidate time / baseline time`, ignoring problems
  where both times are under 50 ms (jitter);
- **path ratio:** median of per-problem `candidate joint length / baseline joint length`.
Print these per family and a final `max` row; the loop reads only that row and the counts.

### Task 1.3: clearance and near-miss metrics

Extend scoring with:
- **min clearance (mm)** along the densified path, from the closest distance between any arm
  geometry and any obstacle (spatialmath geometries have distance queries; use the same geometries
  the checker uses). Report per plan and median per family.
- **near miss:** a valid path whose min clearance is under 1 mm. Counted separately from invalid;
  these are the paths whose verdict can flip between CPUs.
Use `Geometry.DistanceFrom` (negative = penetration depth), not `CheckStateFSConstraints`'s return
value, which is only a lower bound. Test: the thin-wall setup from `TestRecheckCatchesThinWall`,
moved 5 mm off the path, reports clearance about 5 mm and no near miss; and a test that
`DistanceFrom` succeeds for every Panda link geometry against a box and a cylinder, so a full run
can't error halfway.

---

## Phase 2: measure before changing anything

> **Amendment (2026-12-12, found in the first Phase 2 attempt):** a problem's outcome depends on
> which problems ran before it in the same process, because armplanning keeps an unexported
> in-process roadmap registry (`roadmapRegistry`, motionplan/armplanning/roadmap.go) with no reset.
> Measured on unchanged rdk: 3 of the 12 failing problems changed outcome between a full-family run
> and a 12-problem set run, while two fresh processes per problem gave bit-identical results, and
> 4 vs 14 cores gave identical results. So every research run (baselines, sets, full checks) uses
> `run --isolate` (one process per plan). The non-isolated warm-cache runs from the first attempt
> are kept only as evidence. `failing.set` is re-derived from the isolated baseline: the union of
> the CI nightly's 12 and the isolated Mac baseline's failures.

Run on the baseline rdk worktree (no changes), on the user's machine:

1. `bin/mbm-run run --tier=full baseline-mac`, then `bin/mbm-score report baseline-mac`. This is
   the reference; the CI numbers are not (different CPU).
1a. **Noise floor (A/A run).** Run the unchanged baseline again as `baseline-mac-2` and
   `bin/mbm-score diff baseline-mac baseline-mac-2`.
   - Every problem whose outcome differs between the two runs goes in `research/mbm/unstable.set`
     and is passed as `--unstable` to every later diff.
   - Record the A/A `max` time-ratio row (median and p95) and path ratio. For each guardrail with
     fixed limit L and A/A ratio a, the threshold is `1 + max(L - 1, 1.5 x |a - 1|)` (e.g. L = 1.10,
     a = 1.08 gives 1.12).
   - If the A/A run alone breaches a threshold, stop and report: the loop would reject everything
     for noise.
2. For each invalid plan: the min clearance (negative = penetration depth), which segment of the
   returned path collides, and whether that segment was created by the smoother (compare the
   returned waypoints with the planner's pre-smoothing path: add a temporary debug log in the
   worktree, not committed to the fix branch).
3. Identify the bookshelf_tall plan that is invalid on x86 and valid on ARM: it is the valid plan
   with the smallest clearance in that family. Add it to `failing.set`.
4. Freeze `canary.set` from this run.
5. Write the findings as the first rows of `research/mbm/log.tsv` (iteration 0) and a short
   `research/mbm/findings.md`: penetration depths, smoothing vs not, and which candidate fixes the
   numbers support. Reorder the candidate list if the data says so.

---

## Phase 3: the loop

```
best = baseline-mac
for iteration in 1..:
  1. Pick the next hypothesis (candidate list + findings.md; iteration 1 is candidate 0). Write it in one sentence.
  2. Make the smallest rdk change that tests it, in the worktree. One idea per iteration.
  3. go test ./motionplan/... (rdk's own tests, in the worktree). Failing tests: fix or revert.
  4. Fast check: bin/mbm-run run --set=research/mbm/failing.set  it<N>-failing
                 bin/mbm-run run --set=research/mbm/canary.set   it<N>-canary
     (runs use bin/mbm-run, rebuilt against the worktree; scoring uses bin/mbm-score)
     bin/mbm-score diff --unstable=research/mbm/unstable.set best it<N>-failing
     bin/mbm-score diff --unstable=research/mbm/unstable.set best it<N>-canary
     Reject now if canary has any new failure, or if the failing.set fixed count (excluding
     unstable.set) did not go up (unless the iteration is a pure speed-up). Before keeping, rerun
     failing.set once (it<N>-failing-2); a problem counts as fixed only if it is ok in both runs.
     Iteration 1 (candidate 0, diagnostic) skips the reject rule and always does step 5, so its
     time cost is measured; it is then reverted regardless.
  5. Full check (only if 4 passed): bin/mbm-run run --tier=full it<N> (each family in its own
     process, as the nightly does); bin/mbm-score diff --unstable=... best it<N>, and
     bin/mbm-score diff --unstable=... baseline-mac it<N> for the cumulative caps.
  6. Keep if every guardrail holds and the objective improved; then commit in the worktree
     (message: the hypothesis and the measured effect) and set best = it<N>.
     Otherwise first save the attempt as a commit on its own branch (git -C <worktree> switch -c
     mbm-research-it<N>, git add -A, commit, switch back to mbm-research) so later iterations can
     build on it, then revert in the worktree only: git -C /Users/nick.hehr/src/rdk-mbm-research
     checkout -- . && git -C /Users/nick.hehr/src/rdk-mbm-research clean -fd; record why. (Never save
     attempts with plain `git diff`: this repo's diff.external is difftastic, which writes no patch.)
  7. Append one row to research/mbm/log.tsv and commit it.
```

**Objective (higher is better, compared in this order):**
1. Valid successes on all 700 problems at 60 s (`ok` outcomes after the re-check), not counting
   problems in `unstable.set`.
2. Fewer near misses (min clearance under 1 mm). On the CI nightly, 18-63% of ok plans per family
   are near misses (median clearance 0.4-6 mm; `CollisionBufferMM` is 1e-8). A tie-breaker, never
   a guardrail. Scoring with clearance takes about 11 minutes for 700 plans.
3. Lower total median planning time across families.

**Guardrails (any breach = reject, no exceptions):**
- Zero new failures: no problem that is `ok` in `best` may be `invalid`, `error` or `timeout`,
  except problems in `unstable.set`.
- Per family, paired time ratio versus `best` (from `diff`'s `max` row): median at most 1.10 and
  p95 at most 1.20, widened by the A/A formula in Phase 2 step 1a. Pure-speed iterations must not lower
  success.
  **Amended 2026-12-12 after iteration 8 (user decision):** median at most 1.20 and p95 at most 2.0.
  Iterations 1-8 showed no collision-free change fits 1.10/1.20 (checking every state costs 1.34x;
  the best full run, iteration 8, was 1.04-1.18x median, 1.6-2.0x p95, +5% total wall time).
  **Amended again after iteration 9 (user decision):** p95 at most 2.1 (box was 2.029x in iteration 7
  and 2.063x in iteration 9; every other family stayed under 1.93x).
- Per family, paired path ratio median at most 1.05, widened by the same formula.
- Cumulative caps versus `baseline-mac`, so small kept regressions can't compound: paired time
  ratio median at most 1.25, path ratio median at most 1.08.
- rdk's `go test ./motionplan/...` passes.
- No change to motion-testing's scoring, thresholds or problem data during the loop (the yardstick
  stays fixed; harness bugs found mid-loop stop the loop and go to the human). The one allowed
  exception: a problem seen flipping outcome between two runs of the same rdk commit (A/A, a
  failing.set rerun, or Phase 4) is appended to `unstable.set`, with a log.tsv row saying so.
  After it grows, recompute `best`'s objective count with the new set before the next
  comparison. A target problem that lands in `unstable.set` is reported as not fixed, never as
  dropped from the target.

**Log row (`log.tsv` columns):** iteration, date, hypothesis, rdk commit (or "reverted"), files
touched, failing.set fixed/total, canary new failures, full-set valid successes, invalid, near
misses, timeouts, max median-time ratio, max p95-time ratio, max path-length ratio, verdict
(kept/rejected), reason.

**Stop when any holds:**
- All of `failing.set` succeeds, near misses do not increase, and every guardrail holds: done.
- 15 iterations, or 3 consecutive rejected iterations on the same candidate fix (move to the next
  candidate; when the list is exhausted, stop and report).
- A guardrail can only be met by changing the yardstick: stop and ask the human.

---

## Phase 4: confirm and hand off

1. Re-run the final `best` full tier twice more on the user's machine; every kept improvement must
   hold in all three runs (planning is mostly deterministic per seed, but timing near 60 s and
   grazing contacts can flip).
2. Cross-CPU check: push the worktree branch to the user's rdk fork (`hipsterbrown/rdk`, only after
   asking the user), then run the fork's "MBM compare" workflow with that ref as `modified_ref`.
   `use-rdk.sh` clones `viamrobotics/rdk` only, so add an optional `RDK_REPO` input to the workflow
   and script first. The compare must show the fixed problems fixed on x86 too.
3. Write `research/mbm/report.md`: what changed in rdk (diff summary), the before/after table for
   the 12 problems, the guardrail numbers, rejected hypotheses and why, and the risks for the
   motion team (e.g. a clearance margin changes behaviour in tight real cells). Update the doc's
   "First benchmark results" section with a short "after" note and link the report.
4. Hand to the user. Opening an rdk PR is the user's call, not the loop's.

---

## Roles

- **Controller (Opus):** owns the loop: picks hypotheses, reads results, applies the keep/revert
  rule, writes log rows and findings. Never edits rdk itself during an iteration.
- **Implementer (Sonnet), one per iteration:** given the hypothesis, the exact files and the
  guardrails, makes the minimal rdk change and runs step 3. Reports the diff.
- **Reviewer (Opus), on kept changes only:** checks the diff is the stated hypothesis and nothing
  more, and that it doesn't game the benchmark (e.g. special-casing Panda link names, loosening the
  0 mm final check, or skipping validation when time is short).

## Time budget (estimates; measure in Phase 2)

- Fast check (about 80 plans): 3 to 5 minutes on the M4 Pro.
- Full tier (700 plans): about 20 to 30 minutes (the PR tier's 210 plans took 7 minutes).
- About 40 minutes per kept iteration and 5 to 10 per rejected one; 15 iterations is a working day
  at most.
