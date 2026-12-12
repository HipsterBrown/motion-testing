# MotionBenchMaker benchmark for Viam motion planning: design

Date: 2026-12-11. Status: approved in brainstorming, not yet built.
Parent doc: "Motion gap analysis and benchmark suite: Viam vs MoveIt 2" (Claude Doc), Layer 1.

## Goal

Run Viam's arm planner (`armplanning.PlanMotion`) on the MotionBenchMaker (MBM) Panda problem set,
so Viam's planning success, time and path quality can be compared directly with published
MoveIt/OMPL and VAMP numbers, and later with our own MoveIt runs on the same problems.

In scope: Viam only, Layer 1 (planning, offline). Out of scope for this build: the MoveIt runner,
execution in simulation (Layer 2), capability scenarios (Layer 3), minimum clearance, a
repeatability metric, non-Panda robots.

Work happens in the fork `HipsterBrown/motion-testing` (branch `mbm-benchmark`) to try the
workflows before handing them to the motion team.

## Decisions

| Decision | Choice | Why |
| --- | --- | --- |
| Robot | Franka Panda, loaded from URDF | MBM's published numbers are Panda; rdk has no Panda model but loads URDFs with meshes (`referenceframe.KinematicModelFromFile`). |
| Problems | MBM Panda set as published: 7 families x 100 | Comparable with VAMP Table I and OMPL/MoveIt results. |
| Run size | Two tiers: `pr` = fixed 10 problems per family x 3 seeds; `full` = all 700 x 1 seed | Full set is 700 plans; it can't run on every PR. |
| Metrics | Cheap waypoint metrics plus a fine collision re-check | A "success" that clips an obstacle makes the comparison meaningless. |
| Structure | New `mbm` package with its own runner and JSONL results | Keeps the existing per-file CSV scenes untouched. |

## Layout

```
mbm/
  data/
    panda/                    panda.urdf + collision meshes as STL (converted once from VAMP's .obj)
    problems/<family>_panda/  sceneNNNN.yaml + requestNNNN.yaml, raw from MBM (BSD-3)
    pr_subset.txt             fixed 10 problem ids per family for the pr tier
  load.go      MBM YAML -> armplanning.PlanRequest
  run.go       Run(tier, name): plan each problem x seeds, append one JSON line per plan
  metrics.go   per-plan metrics and the fine collision re-check
  report.go    per-family summary markdown; baseline-vs-modified comparison
  ompllog.go   results.jsonl -> OMPL benchmark .log
  mbm_test.go  TestMBM entry point (flags --tier, --name) plus unit checks
cmd-mbm/main.go  run --tier=pr|full <name> | report <a> [b] | ompl-log <name>
```

Families: `table_pick`, `table_under_pick`, `box`, `bookshelf_small`, `bookshelf_tall`,
`bookshelf_thin`, `cage`.

## Data flow

1. Load (`load.go`). Parse `sceneNNNN.yaml` (MoveIt PlanningScene: collision objects as box and
   cylinder primitives with poses; allowed-collision matrix) and `requestNNNN.yaml` (start joint
   state, goal as joint constraints). Build a `PlanRequest`:
   - frame system with the Panda model as frame `arm`, loaded once per process; the start state
     comes from `request.start_state` (the scene's `robot_state` is all zeros);
   - fingers are fixed joints at 0.065 m in the URDF, so start and goal are the 7 arm joints;
   - obstacles in `ObstaclesInWorldFrame` (as `arm_scenes.go` does);
   - goal as a joint-space `PlanState`;
   - the MBM allowed-collision matrix (robot links only, so self-collision only) converted to
     `Constraints.CollisionSpecification[].Allows{Frame1, Frame2}` (`motionplan/constraint.go`),
     with frame names as rdk labels model geometry (`arm:panda_link0`, `model.go`).
   Conventions: MBM uses meters, quaternions as `[x, y, z, w]`, and MoveIt cylinders as
   `[height, radius]`; convert to mm, rdk orientations and `spatialmath.NewCylinder`. All 700
   scenes use only `box` and `cylinder` primitives (checked).
2. Plan (`run.go`). `armplanning.PlanMotion` under a 60 s context timeout, problems in a fixed
   order. Append one line to `results/mbm/<name>/results.jsonl`:
   `{family, problem, seed, outcome, time_s, error, waypoints}`. The run header (first line, or a
   sibling `meta.json`) records rdk version/SHA, motion-testing SHA, CPU model, core count, tier,
   GOMAXPROCS.
3. Score (`metrics.go`). Computed after the run from the JSONL only, never inside the timed loop,
   so results can be rescored when a metric changes.
4. Report (`report.go`, `ompllog.go`). Read-only over the JSONL.

Caching: armplanning keeps process-global caches (roadmap, smart seeds). Problems always run in a
fixed order. In the `full` tier each family runs in a fresh process (cold, one attempt per
problem, as MBM and VAMP measure). In the `pr` tier, run order is fixed so baseline and modified
see the same cache history.

## Metrics

| Metric | Definition |
| --- | --- |
| Outcome | `ok`, `timeout`, `error` (rdk error string kept), `invalid` (planner succeeded, re-check failed) |
| Success @ 1 / 5 / 60 s | outcome `ok` and time <= t; 1 s and 5 s derived from the single 60 s run |
| Planning time | mean, median, p95 over all plans, and over successful plans only |
| Joint path length (rad) | sum of `referenceframe.InputsL2Distance` between waypoints |
| EE path length (mm) | `spatialmath.PathLengthMm` (rdk v1.18.0+) over `panda_hand` poses sampled at the re-check step |
| Smoothness | OMPL's definition (turning angles between consecutive segments), so it matches the `.log` field |
| Invalid paths | count of `invalid`; should be 0 |

Re-check: one `motionplan.ConstraintChecker` per problem (`NewConstraintChecker`,
`constraint_checker.go:67`), 0 mm buffer, the MBM allowed-collision pairs, no topological
constraints. Its other arguments are built from the `PlanRequest`: start and goal poses in the
world frame (forward kinematics of the start and goal joints), moving geometries = the Panda's
geometries at the start configuration, static robot geometries = none, moving frame names =
`{"arm"}`, seed map = the start joints, obstacles = the scene's. If building these by hand turns
out fragile, look for the helper armplanning uses internally and export or copy it.

Each segment is interpolated linearly in joint space by our own code so no joint moves more than
0.1 degrees between checks, calling `CheckStateFSConstraints` at each step. The planner already
checks at joint range / 1000 (about 0.44 degrees on the Panda, `constraint_checker.go:879-897`)
plus an end-effector resolution in mm, so the re-check has to be clearly finer than that to add
anything.

Known limit: the re-check uses Viam's collision code, so it catches resolution misses, not
geometry bugs. Independent geometry checking is Layer 2 (MuJoCo).

## Reports

- `report <name>` -> `results/mbm/<name>/mbm.md`: one row per family (success @ 1/5/60 s, median
  and p95 time, joint and EE length, smoothness, invalid count); header with SHA, CPU, cores, tier.
- `report <baseline> <modified>` -> same table with deltas. Flag a family when: success drops more
  than 2 points; median time grows more than 10% and more than 5 ms; path length grows more than
  5%; more invalid paths than the baseline. On the `pr` tier, flags are shown but informational and time is never flagged; only a
  full-tier comparison fails (one plan in 30 exceeds the 2-point success threshold, and grazing
  contacts can flip a re-check verdict between CPUs).
- `ompl-log <name>` -> one OMPL benchmark `.log` per family: experiment = family, one planner
  `viam_armplanning`, properties named as OMPL does (`time REAL`, `solved BOOLEAN`,
  `solution length REAL`, `solution smoothness REAL`, ...). `ompl_benchmark_statistics.py` turns
  these into a Planner Arena database.

## CI in the fork

Both workflows live in `HipsterBrown/motion-testing` and check out `viamrobotics/rdk`; no rdk
change is needed to try them.

- `mbm-compare.yml` (`workflow_dispatch`, inputs `baseline_ref` default = the rdk version pinned in
  `go.mod`, `modified_ref` default `main`):
  for each ref, `go mod edit -replace go.viam.com/rdk=<rdk checkout of that ref>` then
  `go mod tidy` (rdk main's dependencies differ from the pinned version), run
  `go test ./mbm -run TestMBM --tier=pr --name=<ref>`, then `cmd-mbm report baseline modified`
  to the job summary; upload `results/mbm` as an artifact. This rehearses what the rdk
  `Motion Benchmarks` workflow would add to its sticky PR comment.
- `mbm-nightly.yml` (`schedule` nightly, plus `workflow_dispatch`): `full` tier against rdk
  `main`, one process per family, uploads `results.jsonl`, `mbm.md` and `.log` files; posts
  `mbm.md` to the job summary. GitHub-hosted runner for now; record that time numbers from it are
  indicative only. Scheduled workflows are off by default in forks: enable Actions on the fork.

The existing `TestDefault` scenes are untouched. rdk's workflow runs
`go test ./... -run TestDefault --name=X` and `go test ./... -run TestScores --baselineDir=...
--modifiedDir=...`, and every test binary under `./...` receives those flags. So `mbm`'s test file
declares `name`, `baselineDir` and `modifiedDir` (plus its own `tier`); otherwise the `mbm`
binary fails with "flag provided but not defined". `-run TestDefault` then matches nothing in
`mbm`, which is fine.

Budget: `pr` tier is 70 problems x 3 seeds x 2 builds = 420 plans. Measure locally first; if it
would push the rdk workflow past 30 minutes, cut to 5 problems per family.

Hand-off to the motion team (later, not this build): add the `pr` tier steps to rdk's
`.github/workflows/motion-benchmarks.yml` after the existing ones and append `mbm.md` to the
sticky comment; move the nightly job to `viamrobotics/motion-testing` on a dedicated machine.

## Testing

- `load_test.go`: one problem per family loads; 7 moving joints; obstacle count matches the YAML;
  start state is collision-free under the re-check.
- `metrics_test.go`: a two-waypoint path whose segment crosses a 1 mm box (both endpoints clear)
  fails the re-check; smoothness of a straight path is 0; success @ 1 s is false for a
  1.5 s plan and true @ 5 s.
- `ompllog_test.go`: a fixed `results.jsonl` produces a golden `.log` byte for byte.

## Pre-build work

0. Bump `go.mod` from rdk v1.6.0 to the latest stable release (at least v1.18.0, for
   `PathLengthMm`). That pinned version is also the CI baseline default (see below).
   Run the existing `TestDefault` scenes once afterwards to make sure they still plan.
1. Panda meshes: VAMP's URDF references `.obj` collision meshes, and rdk reads only `.ply` and
   `.stl` (`referenceframe/model_urdf.go:315-320`). Its `package://meshes/...` paths also lose
   their first segment (`xml_conversions.go:30-35`). Convert the collision meshes to STL once with
   a small script kept in `mbm/data/panda/convert.py` (not run in CI), and rewrite the URDF
   paths. Each link has exactly one `<collision>` element, so no meshes need merging.
2. License of the Panda URDF and meshes (robowflex_resources / VAMP) allows committing them.
   MBM problems are BSD-3 (Rice University); keep its notice in `mbm/data/problems/LICENSE`.
3. Fingers: the VAMP URDF already fixes the fingers at 0.065 m and its `<mimic>` sits on a fixed
   joint, which rdk ignores. Nothing to do; the loader holds no finger inputs.
4. Panda joint limits in the URDF match robowflex_resources' (the problems were generated
   against them).

## Open questions

- PR subset selection: first 10 ids per family, or 10 chosen to span easy and hard? Default:
  first 10, revisit once full-tier results show which problems are slow.
- Whether `PlanMotion`'s own timeout option should be used instead of a context timeout, so a
  timeout is reported as a planner outcome rather than a cancelled context.
