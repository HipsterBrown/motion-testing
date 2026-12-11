# MotionBenchMaker Benchmark Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Run Viam's arm planner on the 700 MotionBenchMaker (MBM) Panda problems, score each plan (success, time, path quality, fine collision re-check), and report per-family results as markdown and OMPL benchmark logs.

**Architecture:** A new `mbm` Go package in `motion-testing` loads MBM YAML problems into `armplanning.PlanRequest`s against a Panda URDF, plans them and appends one JSON line per plan. Scoring, reports and OMPL log export read only those JSON lines. `cmd-mbm` is the single entry point (`run`, `report`, `ompl-log`). Two GitHub workflows in the fork `HipsterBrown/motion-testing` run it.

**Tech Stack:** Go (rdk v1.19.0 needs go 1.26.10; the go directive bumps in Task 1), `go.viam.com/rdk` v1.19.0 (`motionplan`, `armplanning`, `referenceframe`, `spatialmath`), `gopkg.in/yaml.v3`, `github.com/montanaflynn/stats`, Python 3 stdlib (one-time mesh conversion), GitHub Actions.

**Spec:** `docs/superpowers/specs/2026-12-11-mbm-benchmark-design.md`. Deviations from it, decided while planning:
- Running is `go run ./cmd-mbm run ...` rather than a `TestMBM` test entry. One entry point, no `go test -timeout` games. The `mbm` test file still declares `name`, `baselineDir`, `modifiedDir` flags so rdk's `go test ./...` steps don't break.
- No `pr_subset.txt`: the PR tier is problems 1-10 of each family, a constant.
- Results are one JSONL file per family (`results/mbm/<name>/<family>.jsonl`) so the full tier's one-process-per-family runs never share a file.
- Timeout is `PlannerOptions.Timeout = 60` (seconds); a failure taking >= 95% of it is classed `timeout`.
- Time stats are over successful plans only (as MBM and VAMP report); the success columns carry failures.
- Licenses checked: MBM problems are BSD-3 (Rice University); VAMP's Panda URDF and meshes are Apache-2.0 (VAMP `LICENSE.txt`, originally franka_ros, Apache-2.0).

**Working copy:** `/Users/nick.hehr/src/motion-testing`, branch `mbm-benchmark`, remote `origin` = `HipsterBrown/motion-testing`, `upstream` = `viamrobotics/motion-testing`. Source data was extracted to scratch:
- `SRC=/private/tmp/claude-501/s/232849011374/scratchpad/clones` with `$SRC/vamp/resources/panda` (URDF + meshes) and `$SRC/ex/problems/<family>_panda/{sceneNNNN,requestNNNN}.yaml`; `$SRC/mbm/LICENSE`.
- If scratch was cleared: `gh repo clone KavrakiLab/vamp $SRC/vamp -- --depth 1`, `gh repo clone KavrakiLab/motion_bench_maker $SRC/mbm -- --depth 1`, `mkdir -p $SRC/ex && tar -xjf $SRC/vamp/resources/panda/problems.tar.bz2 -C $SRC/ex`.

**Facts the code relies on (rdk v1.19.0):**
- `armplanning.PlanRequest{FrameSystem, Goals, StartState, ObstaclesInWorldFrame, Constraints, PlannerOptions}`; `armplanning.PlanMotion(ctx, logger, req) (motionplan.Plan, *PlanMeta, error)`; `armplanning.NewPlanState(poses, configuration)`; `armplanning.NewBasicPlannerOptions()` with `Timeout float64` (s) and `RandomSeed int`; `armplanning.ClearSeedCache()`.
- `plan.Trajectory().GetFrameInputs(name) ([][]referenceframe.Input, error)`; `referenceframe.Input = float64`.
- The checker ignores every collision already present at its seed configuration (`computeInitialCollisionsToIgnore`, `constraint_checker.go:771`). So a checker seeded at a problem's start can't judge the start itself; tests check the start with a checker seeded at the goal. Collisions present at a problem's start are never re-checked, which is fine because MBM starts are valid.
- `motionplan.NewConstraintChecker(bufferMM, constraints, startPoses, goalPoses, fs, moving, static, movingFrameNames, seed *LinearInputs, obstacles *GeometriesInFrame, logger, cache)`; `(*ConstraintChecker).CheckStateFSConstraints(ctx, &motionplan.StateFS{Configuration, FS}) (float64, error)`: non-nil error = violation.
- `motionplan.Constraints{CollisionSpecification []CollisionSpecification}`, `CollisionSpecification{Allows []CollisionSpecificationAllowedFrameCollisions{Frame1, Frame2}}`.
- `referenceframe.KinematicModelFromFile(path, name)` requires a URDF with exactly one leaf link (`referenceframe/model_json.go:146-160`), so the converter chains the Panda's fixed finger and grasp-target joints into one line. URDF meshes must be binary `.stl` or `.ply`, in meters (rdk scales x1000); `package://pkg/rest` resolves to `rest` relative to the URDF. Model geometries are labelled `<modelName>:<inner label>`.
- `referenceframe.FrameSystemInputs` is `map[string][]Input`, with `.ToLinearInputs()`; `(*LinearInputs).ComputePoses(fs)`; `referenceframe.FrameSystemGeometries(fs, inputs)`; `referenceframe.InputsL2Distance(a, b)`.
- `spatialmath.NewBox(pose, dims r3.Vector, label)`, `spatialmath.NewCylinder(pose, radius, height, label)` (centered, axis along local Z), `spatialmath.Quaternion` is `quat.Number` (`Real, Imag, Jmag, Kmag`), `spatialmath.PathLengthMm([]Pose)`.
- `go.viam.com/rdk` links nlopt through cgo: CI needs `sudo apt-get install -y pkg-config libnlopt-dev` (as `.github/workflows/ci.yml` does).
- Lint (`.golangci.yaml`): gci import groups (module's own packages in their own group), forbidigo (no `fmt.Print*`), errcheck (check `Close`), gosec G306 (file mode `0o600`), noctx (`exec.CommandContext`), usetesting (`t.Context()` in tests), lll (140 columns).
- armplanning caches: smart seeds (cleared by `ClearSeedCache`), an on-disk roadmap when `MOTION_ROADMAP_CACHE_DIR` is set (we set it to `""`), and an in-process roadmap registry with no public reset. So problems within one family run warm, in a fixed order. Reports must say so.
- MBM YAML: quaternions are `[x, y, z, w]`; cylinder `dimensions` are `[height, radius]`; box `dimensions` are full side lengths; all positions in meters in the world frame; start in `request.start_state.joint_state` (7 arm joints + 2 fingers); goal in `goal_constraints[0].joint_constraints`. Only `box` and `cylinder` primitives exist across all 700 scenes. Key order varies between files (fine for a YAML parser).

## File structure

| File | Responsibility |
| --- | --- |
| `go.mod`, `go.sum` | rdk v1.6.0 -> v1.19.0 |
| `mbm/data/panda/convert.py` | one-time .obj -> binary STL and URDF rewrite (not run in CI) |
| `mbm/data/panda/panda.urdf`, `mbm/data/panda/collision/*.stl`, `mbm/data/panda/LICENSE` | Panda model for rdk |
| `mbm/data/problems/<family>_panda/*.yaml`, `mbm/data/problems/LICENSE` | MBM problems, raw |
| `mbm/load.go` | families, Panda model, YAML -> `Problem` |
| `mbm/run.go` | tiers, `Record`, `Meta`, `Run`, results IO |
| `mbm/metrics.go` | re-check, path lengths, smoothness, `Score` |
| `mbm/report.go` | per-family summaries, markdown, comparison, regression rule |
| `mbm/ompllog.go` | OMPL benchmark log writer |
| `mbm/flags_test.go` | no-op flags so rdk's `go test ./...` flags don't fail this package |
| `mbm/*_test.go` | one small test file per source file |
| `cmd-mbm/main.go` | `run`, `report`, `ompl-log` |
| `mbm/ci/use-rdk.sh` | point go.mod's rdk at a git ref |
| `.github/workflows/mbm-compare.yml`, `.github/workflows/mbm-nightly.yml` | fork CI |
| `README.md` | new "MotionBenchMaker benchmark" section |

---

### Task 1: Bump rdk to v1.19.0

**Files:**
- Modify: `go.mod`, `go.sum` (and any existing `.go` file that no longer compiles)

- [ ] **Step 1: Bump**

```bash
cd /Users/nick.hehr/src/motion-testing
go get go.viam.com/rdk@v1.19.0 && go mod tidy
```

- [ ] **Step 2: Build and vet**

Run: `go build ./... && go vet ./...`
Expected: no output (the `go` directive in go.mod becomes 1.26.10; that's expected). If an rdk API used by `scenes.go`, `arm_scenes.go`, `evaluate.go`, `ordered_sequences.go` or `cmd-cli` changed, fix the call to the v1.19.0 signature (look it up with `go doc go.viam.com/rdk/<pkg> <Symbol>`). Change only what is needed to compile.

- [ ] **Step 3: Run the existing scenes once**

Run: `go test . -run TestDefault --name=bump -timeout 0 -v 2>&1 | tail -20`
Expected: `PASS`. This plans every existing scene and the ordered sequence; it can take a while. Then `go test . -run TestScores --baselineDir=bump --modifiedDir=bump -v | tail -5` → `PASS`.

- [ ] **Step 4: Lint**

Run: `make lint`
Expected: no findings (or only findings that already existed on `main`; don't fix unrelated ones).

- [ ] **Step 5: Commit**

```bash
git add go.mod go.sum $(git diff --name-only -- '*.go')
git commit -m "Update rdk to v1.19.0"
```

---

### Task 2: Panda model for rdk

**Files:**
- Create: `mbm/data/panda/convert.py`, `mbm/data/panda/panda.urdf` (generated), `mbm/data/panda/collision/*.stl` (generated), `mbm/data/panda/LICENSE`
- Create: `mbm/load.go` (model loading only, rest in Task 4)
- Test: `mbm/load_test.go`

- [ ] **Step 1: Write the converter**

`mbm/data/panda/convert.py`:

```python
#!/usr/bin/env python3
"""One-time conversion of VAMP's Panda URDF for rdk. Not run in CI.

rdk reads only binary STL/PLY meshes, so collision .obj meshes become binary STL (units stay
meters; rdk scales to mm). <visual> elements are dropped because their .obj meshes would fail to
load and rdk does not use them for planning. rdk also needs exactly one leaf link, but the Panda's
hand has three fixed children (two fingers and the grasp target), so they are re-chained
hand -> leftfinger -> rightfinger -> grasptarget with offsets that keep every world pose the same.

Usage: python3 mbm/data/panda/convert.py <vamp>/resources/panda
Writes panda.urdf and collision/*.stl next to this script.
"""
import pathlib
import re
import struct
import sys


def obj_triangles(path):
    verts, tris = [], []
    for line in path.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v":
            verts.append(tuple(float(x) for x in parts[1:4]))
        elif parts[0] == "f":
            idx = [int(p.split("/")[0]) for p in parts[1:]]
            idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
            for k in range(1, len(idx) - 1):  # fan-triangulate polygons
                tris.append((verts[idx[0]], verts[idx[k]], verts[idx[k + 1]]))
    return tris


def write_binary_stl(path, tris):
    with path.open("wb") as f:
        f.write(b"converted from VAMP panda collision mesh".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for tri in tris:
            f.write(struct.pack("<3f", 0.0, 0.0, 0.0))  # normal, unused by rdk
            for v in tri:
                f.write(struct.pack("<3f", *v))
            f.write(b"\0\0")


def rechain(urdf, joint, old_parent, new_parent, xyz):
    """Re-parent a fixed joint and set its origin xyz (rpy stays 0 0 0)."""
    pattern = re.compile(r'(<joint name="%s".*?</joint>)' % joint, re.S)
    m = pattern.search(urdf)
    assert m, f"joint {joint} not found"
    block = m.group(1)
    assert 'type="fixed"' in block and f'link="{old_parent}"' in block, block
    new = block.replace(f'<parent link="{old_parent}"', f'<parent link="{new_parent}"')
    new, n = re.subn(r'xyz="[^"]*"', f'xyz="{xyz}"', new, count=1)
    assert n == 1 and 'rpy="0 0 0"' in new, block
    return urdf.replace(block, new)


def main():
    src = pathlib.Path(sys.argv[1])
    out = pathlib.Path(__file__).resolve().parent
    (out / "collision").mkdir(exist_ok=True)
    for obj in sorted((src / "meshes" / "collision").glob("*.obj")):
        tris = obj_triangles(obj)
        assert tris, f"no triangles in {obj}"
        write_binary_stl(out / "collision" / (obj.stem + ".stl"), tris)
        print(f"{obj.name}: {len(tris)} triangles")
    urdf = (src / "panda.urdf").read_text()
    urdf = re.sub(r"<visual\b.*?</visual>", "", urdf, flags=re.S)
    urdf = re.sub(r"package://meshes/collision/(\w+)\.obj", r"collision/\1.stl", urdf)
    assert ".obj" not in urdf, "an .obj reference survived the rewrite"
    # Original: both fingers and the grasp target hang off panda_hand, with
    # leftfinger at (0, 0.065, 0.0584), rightfinger at (0, -0.065, 0.0584), grasptarget at (0, 0, 0.105).
    urdf = rechain(urdf, "panda_finger_joint2", "panda_hand", "panda_leftfinger", "0 -0.13 0")
    urdf = rechain(urdf, "panda_grasptarget_hand", "panda_hand", "panda_rightfinger", "0 0.065 0.0466")
    (out / "panda.urdf").write_text(urdf)


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Run it and add the license**

```bash
SRC=/private/tmp/claude-501/s/232849011374/scratchpad/clones
python3 mbm/data/panda/convert.py $SRC/vamp/resources/panda
cp $SRC/vamp/LICENSE.txt mbm/data/panda/LICENSE
ls mbm/data/panda/collision && grep -c "<collision>" mbm/data/panda/panda.urdf
```

Expected: one line per mesh with a non-zero triangle count; `collision/` holds `finger.stl hand.stl link0.stl ... link7.stl`; `<collision>` count 11. Prepend this line to `mbm/data/panda/LICENSE`: `Panda URDF and meshes from KavrakiLab/vamp resources/panda (originally franka_ros), converted by convert.py.`

- [ ] **Step 3: Write the failing test**

`mbm/load_test.go`:

```go
package mbm

import (
	"slices"
	"testing"
)

func TestPandaModel(t *testing.T) {
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	if got := len(model.DoF()); got != 7 {
		t.Fatalf("DoF = %d, want 7", got)
	}
	gif, err := model.Geometries(make([]float64, 7))
	if err != nil {
		t.Fatal(err)
	}
	var labels []string
	for _, g := range gif.Geometries() {
		labels = append(labels, g.Label())
	}
	// Allowed-collision pairs from MBM name links; they must match rdk's geometry labels.
	for _, link := range []string{"panda_link0", "panda_link7", "panda_hand", "panda_leftfinger"} {
		if !slices.Contains(labels, geometryLabel(link)) {
			t.Errorf("no geometry labelled %q; labels: %v", geometryLabel(link), labels)
		}
	}
}
```

- [ ] **Step 4: Run test to verify it fails**

Run: `go test ./mbm -run TestPandaModel`
Expected: FAIL, `undefined: pandaModel`.

- [ ] **Step 5: Minimal implementation**

`mbm/load.go`:

```go
// Package mbm runs Viam's arm planner on the MotionBenchMaker (MBM) Panda problem set and scores
// the results, so they can be compared with published MoveIt/OMPL and VAMP numbers.
package mbm

import (
	"path/filepath"
	"runtime"
	"sync"

	"go.viam.com/rdk/referenceframe"
)

// armName is the Panda's frame name in every frame system we build.
const armName = "arm"

// dataDir is this package's data folder. Resolved from the source path so the CLI works from any
// working directory; it is always built from source.
func dataDir() string {
	_, file, _, _ := runtime.Caller(0)
	return filepath.Join(filepath.Dir(file), "data")
}

// pandaModel loads the Panda once per process; models are immutable and safe to share.
var pandaModel = sync.OnceValues(func() (referenceframe.Model, error) {
	return referenceframe.KinematicModelFromFile(filepath.Join(dataDir(), "panda", "panda.urdf"), armName)
})

// geometryLabel is the label rdk gives a URDF link's collision geometry inside the arm model.
func geometryLabel(link string) string {
	return armName + ":" + link
}
```

- [ ] **Step 6: Run test**

Run: `go test ./mbm -run TestPandaModel -v`
Expected: PASS. If loading fails with `need exactly one end effector`, the re-chaining in `convert.py` missed a joint: print the URDF's joints and parents, fix `rechain` calls, re-run Step 2. If it fails on labels, read the printed labels and change `geometryLabel` to produce them (e.g. if rdk labels `arm:panda_link0_collision`, append that suffix). If model loading fails, read the error; the likely causes are a mesh path (fix the regex in `convert.py`, re-run Step 2) or an unsupported URDF element (strip it in `convert.py`).

- [ ] **Step 7: Commit**

```bash
git add mbm/data/panda mbm/load.go mbm/load_test.go
git commit -m "mbm: add Panda model converted for rdk"
```

---

### Task 3: MBM problem data and the rdk flag guard

**Files:**
- Create: `mbm/data/problems/<family>_panda/*.yaml` (copied), `mbm/data/problems/LICENSE`
- Create: `mbm/flags_test.go`

- [ ] **Step 1: Copy the problems and license**

```bash
SRC=/private/tmp/claude-501/s/232849011374/scratchpad/clones
mkdir -p mbm/data/problems
cp -R $SRC/ex/problems/*_panda mbm/data/problems/
cp $SRC/mbm/LICENSE mbm/data/problems/LICENSE
ls mbm/data/problems && ls mbm/data/problems/cage_panda | wc -l && du -sh mbm/data/problems
```

Expected: 7 `<family>_panda` folders; 200 files in `cage_panda`; about 7 MB. Prepend to the LICENSE: `MotionBenchMaker Panda problems (KavrakiLab/motion_bench_maker), as shipped in KavrakiLab/vamp resources/panda/problems.tar.bz2.`

- [ ] **Step 2: Add the flag guard**

rdk's Motion Benchmarks workflow runs `go test ./... -run TestDefault --name=X` and `go test ./... -run TestScores --baselineDir=A --modifiedDir=B`; every test binary under `./...` receives those flags and fails on undefined ones.

`mbm/flags_test.go`:

```go
package mbm

import "flag"

// rdk's Motion Benchmarks workflow passes these to every package under ./...; this package
// ignores them but must define them or its test binary exits with "flag provided but not defined".
var (
	_ = flag.String("name", "", "ignored; used by the root package's TestDefault")
	_ = flag.String("baselineDir", "", "ignored; used by the root package's TestScores")
	_ = flag.String("modifiedDir", "", "ignored; used by the root package's TestScores")
)
```

- [ ] **Step 3: Verify the guard**

Run: `go test ./mbm -run TestDefault --name=x && go test ./mbm -run TestScores --baselineDir=a --modifiedDir=b`
Expected: both print `ok ... [no tests to run]`. To see the guard matter, run `mv mbm/flags_test.go mbm/flags_test.go.off && go test ./mbm -run TestDefault --name=x; mv mbm/flags_test.go.off mbm/flags_test.go` → expected failure `flag provided but not defined: -name`.

- [ ] **Step 4: Commit**

```bash
git add mbm/data/problems mbm/flags_test.go
git commit -m "mbm: add MotionBenchMaker Panda problems"
```

---

### Task 4: Load problems into plan requests

**Files:**
- Modify: `mbm/load.go`
- Test: `mbm/load_test.go`

- [ ] **Step 1: Write the failing tests**

Append to `mbm/load_test.go` (add `"go.viam.com/rdk/logging"` to imports; `"context"` only for the TEMP stub below):

```go
func TestLoadEveryFamily(t *testing.T) {
	for _, family := range Families {
		p, err := Load(family, 1)
		if err != nil {
			t.Fatalf("%s: %v", family, err)
		}
		if len(p.Start) != 7 || len(p.Goal) != 7 {
			t.Fatalf("%s: start %d joints, goal %d joints, want 7", family, len(p.Start), len(p.Goal))
		}
		if len(p.Obstacles) == 0 {
			t.Fatalf("%s: no obstacles", family)
		}
	}
}

func TestLoadBookshelfSmall1(t *testing.T) {
	p, err := Load("bookshelf_small", 1)
	if err != nil {
		t.Fatal(err)
	}
	// scene0001.yaml: Can1-3 (cylinders), shelf_bottom, shelf_top, side_left, side_right (boxes).
	if len(p.Obstacles) != 7 {
		t.Fatalf("obstacles = %d, want 7", len(p.Obstacles))
	}
	want := []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	for i := range want {
		if p.Start[i] != want[i] {
			t.Fatalf("start = %v, want %v", p.Start, want)
		}
	}
	if p.Goal[0] != 1.48904932702624 {
		t.Fatalf("goal[0] = %v, want 1.48904932702624", p.Goal[0])
	}
}

// Start and goal of a published problem must be collision-free under our scene conversion; if
// not, the conversion (units, quaternion order, cylinder dims) is wrong. A checker ignores
// collisions present at its seed (the start), so each end is checked by a checker seeded at the other.
func TestStartAndGoalCollisionFree(t *testing.T) {
	ctx := t.Context()
	logger := logging.NewBlankLogger("test")
	for _, family := range Families {
		for id := 1; id <= 3; id++ {
			p, err := Load(family, id)
			if err != nil {
				t.Fatal(err)
			}
			fromStart, err := newChecker(p, logger)
			if err != nil {
				t.Fatalf("%s %d: %v", family, id, err)
			}
			if err := fromStart.check(ctx, p.Goal); err != nil {
				t.Errorf("%s %d goal in collision: %v", family, id, err)
			}
			swapped := *p
			swapped.Start, swapped.Goal = p.Goal, p.Start
			fromGoal, err := newChecker(&swapped, logger)
			if err != nil {
				t.Fatalf("%s %d: %v", family, id, err)
			}
			if err := fromGoal.check(ctx, p.Start); err != nil {
				t.Errorf("%s %d start in collision: %v", family, id, err)
			}
		}
	}
}
```

`newChecker` and `check` come in Task 6; this test will not compile until then. Put `TestStartAndGoalCollisionFree` in the file now but run only the other two in this task.

- [ ] **Step 2: Run to verify failure**

Run: `go test ./mbm -run 'TestLoad' 2>&1 | head -5`
Expected: build failure, `undefined: Families` / `undefined: Load` / `undefined: newChecker`.

To run this task's tests before Task 6 exists, temporarily add to `load_test.go` and delete in Task 6 Step 3:

```go
// TEMP until Task 6.
type checker struct{}

func newChecker(*Problem, logging.Logger) (*checker, error)        { return &checker{}, nil }
func (*checker) check(context.Context, []float64) error             { return nil }
```

- [ ] **Step 3: Implement**

Add to `mbm/load.go` (merge imports: `fmt`, `os`, `github.com/golang/geo/r3`, `gopkg.in/yaml.v3`, `go.viam.com/rdk/motionplan`, `go.viam.com/rdk/motionplan/armplanning`, `go.viam.com/rdk/spatialmath`):

```go
// Families is the MBM Panda problem set, in run order.
var Families = []string{
	"table_pick", "table_under_pick", "box", "bookshelf_small", "bookshelf_tall", "bookshelf_thin", "cage",
}

// ProblemsPerFamily is how many problems MBM publishes per family.
const ProblemsPerFamily = 100

// armJoints are the Panda's arm joints in model input order; MBM files also list two finger
// joints, which the converted URDF fixes at 0.065 m.
var armJoints = []string{
	"panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7",
}

// Problem is one MBM problem converted for rdk.
type Problem struct {
	Family      string
	ID          int
	Start, Goal []float64
	Obstacles   []spatialmath.Geometry
	Allowed     []motionplan.CollisionSpecificationAllowedFrameCollisions
	FS          *referenceframe.FrameSystem
}

// Request builds a fresh plan request for the problem. Fresh per plan because armplanning keeps
// private state on the request.
func (p *Problem) Request(opts *armplanning.PlannerOptions) *armplanning.PlanRequest {
	return &armplanning.PlanRequest{
		FrameSystem:           p.FS,
		StartState:            armplanning.NewPlanState(nil, referenceframe.FrameSystemInputs{armName: p.Start}),
		Goals:                 []*armplanning.PlanState{armplanning.NewPlanState(nil, referenceframe.FrameSystemInputs{armName: p.Goal})},
		ObstaclesInWorldFrame: referenceframe.NewGeometriesInFrame(referenceframe.World, p.Obstacles),
		Constraints:           p.constraints(),
		PlannerOptions:        opts,
	}
}

func (p *Problem) constraints() *motionplan.Constraints {
	return &motionplan.Constraints{
		CollisionSpecification: []motionplan.CollisionSpecification{{Allows: p.Allowed}},
	}
}

type sceneYAML struct {
	World struct {
		CollisionObjects []struct {
			ID         string `yaml:"id"`
			Primitives []struct {
				Type       string    `yaml:"type"`
				Dimensions []float64 `yaml:"dimensions"`
			} `yaml:"primitives"`
			PrimitivePoses []struct {
				Position    []float64 `yaml:"position"`
				Orientation []float64 `yaml:"orientation"`
			} `yaml:"primitive_poses"`
		} `yaml:"collision_objects"`
	} `yaml:"world"`
	ACM struct {
		EntryNames  []string `yaml:"entry_names"`
		EntryValues [][]bool `yaml:"entry_values"`
	} `yaml:"allowed_collision_matrix"`
}

type jointState struct {
	Name     []string  `yaml:"name"`
	Position []float64 `yaml:"position"`
}

type requestYAML struct {
	StartState struct {
		JointState jointState `yaml:"joint_state"`
	} `yaml:"start_state"`
	GoalConstraints []struct {
		JointConstraints []struct {
			JointName string  `yaml:"joint_name"`
			Position  float64 `yaml:"position"`
		} `yaml:"joint_constraints"`
	} `yaml:"goal_constraints"`
}

// Load reads problem id (1-based) of an MBM family.
func Load(family string, id int) (*Problem, error) {
	dir := filepath.Join(dataDir(), "problems", family+"_panda")
	var scene sceneYAML
	if err := readYAML(filepath.Join(dir, fmt.Sprintf("scene%04d.yaml", id)), &scene); err != nil {
		return nil, err
	}
	var req requestYAML
	if err := readYAML(filepath.Join(dir, fmt.Sprintf("request%04d.yaml", id)), &req); err != nil {
		return nil, err
	}

	p := &Problem{Family: family, ID: id}
	var err error
	if p.Start, err = armInputs(req.StartState.JointState.Name, req.StartState.JointState.Position); err != nil {
		return nil, fmt.Errorf("%s %d start: %w", family, id, err)
	}
	if len(req.GoalConstraints) != 1 {
		return nil, fmt.Errorf("%s %d: %d goal constraints, want 1", family, id, len(req.GoalConstraints))
	}
	var names []string
	var positions []float64
	for _, jc := range req.GoalConstraints[0].JointConstraints {
		names = append(names, jc.JointName)
		positions = append(positions, jc.Position)
	}
	if p.Goal, err = armInputs(names, positions); err != nil {
		return nil, fmt.Errorf("%s %d goal: %w", family, id, err)
	}

	for _, obj := range scene.World.CollisionObjects {
		if len(obj.Primitives) != len(obj.PrimitivePoses) {
			return nil, fmt.Errorf("%s %d %s: %d primitives, %d poses", family, id, obj.ID, len(obj.Primitives), len(obj.PrimitivePoses))
		}
		for i, prim := range obj.Primitives {
			label := obj.ID
			if len(obj.Primitives) > 1 {
				label = fmt.Sprintf("%s_%d", obj.ID, i)
			}
			pp := obj.PrimitivePoses[i]
			g, err := primitive(prim.Type, prim.Dimensions, mbmPose(pp.Position, pp.Orientation), label)
			if err != nil {
				return nil, fmt.Errorf("%s %d: %w", family, id, err)
			}
			p.Obstacles = append(p.Obstacles, g)
		}
	}

	names = scene.ACM.EntryNames
	for i := range names {
		for j := i + 1; j < len(names); j++ {
			if scene.ACM.EntryValues[i][j] {
				p.Allowed = append(p.Allowed, motionplan.CollisionSpecificationAllowedFrameCollisions{
					Frame1: geometryLabel(names[i]), Frame2: geometryLabel(names[j]),
				})
			}
		}
	}

	model, err := pandaModel()
	if err != nil {
		return nil, err
	}
	p.FS = referenceframe.NewEmptyFrameSystem("mbm")
	if err := p.FS.AddFrame(model, p.FS.World()); err != nil {
		return nil, err
	}
	return p, nil
}

func readYAML(path string, v any) error {
	b, err := os.ReadFile(path)
	if err != nil {
		return err
	}
	return yaml.Unmarshal(b, v)
}

// armInputs picks the 7 arm joints, in model order, out of a named joint list.
func armInputs(names []string, positions []float64) ([]float64, error) {
	if len(names) != len(positions) {
		return nil, fmt.Errorf("%d names, %d positions", len(names), len(positions))
	}
	byName := map[string]float64{}
	for i, n := range names {
		byName[n] = positions[i]
	}
	out := make([]float64, len(armJoints))
	for i, n := range armJoints {
		v, ok := byName[n]
		if !ok {
			return nil, fmt.Errorf("missing joint %s", n)
		}
		out[i] = v
	}
	return out, nil
}

// mbmPose converts an MBM position (meters) and [x, y, z, w] quaternion to an rdk pose (mm).
func mbmPose(pos, q []float64) spatialmath.Pose {
	return spatialmath.NewPose(
		r3.Vector{X: pos[0] * 1000, Y: pos[1] * 1000, Z: pos[2] * 1000},
		&spatialmath.Quaternion{Real: q[3], Imag: q[0], Jmag: q[1], Kmag: q[2]},
	)
}

// primitive converts a MoveIt SolidPrimitive (meters) to an rdk geometry (mm).
func primitive(kind string, dims []float64, pose spatialmath.Pose, label string) (spatialmath.Geometry, error) {
	switch kind {
	case "box":
		if len(dims) != 3 {
			return nil, fmt.Errorf("%s: box has %d dims", label, len(dims))
		}
		return spatialmath.NewBox(pose, r3.Vector{X: dims[0] * 1000, Y: dims[1] * 1000, Z: dims[2] * 1000}, label)
	case "cylinder": // MoveIt: [height, radius]
		if len(dims) != 2 {
			return nil, fmt.Errorf("%s: cylinder has %d dims", label, len(dims))
		}
		return spatialmath.NewCylinder(pose, dims[1]*1000, dims[0]*1000, label)
	default:
		return nil, fmt.Errorf("%s: unsupported primitive %q", label, kind)
	}
}
```

If `go doc go.viam.com/rdk/spatialmath Quaternion` shows the composite literal doesn't satisfy `spatialmath.Orientation`, use `spatialmath.QuatToOVD(quat.Number{Real: q[3], Imag: q[0], Jmag: q[1], Kmag: q[2]})` (import `gonum.org/v1/gonum/num/quat`).

- [ ] **Step 4: Run tests**

Run: `go mod tidy && go test ./mbm -run 'TestLoad|TestPandaModel' -v`
Expected: PASS (`yaml.v3` moves from indirect to direct in go.mod).

- [ ] **Step 5: Commit**

```bash
git add go.mod go.sum mbm/load.go mbm/load_test.go
git commit -m "mbm: load MotionBenchMaker problems into plan requests"
```

---

### Task 5: Run problems and record results

**Files:**
- Create: `mbm/run.go`
- Test: `mbm/run_test.go`

- [ ] **Step 1: Write the failing tests**

`mbm/run_test.go`:

```go
package mbm

import (
	"errors"
	"os"
	"path/filepath"
	"reflect"
	"testing"
)

func TestClassify(t *testing.T) {
	cases := []struct {
		err   error
		took  float64
		want  string
	}{
		{nil, 0.2, "ok"},
		{errors.New("motion planner failed to find path"), 59.5, "timeout"},
		{errors.New("zero IK solutions produced"), 0.1, "error"},
	}
	for _, c := range cases {
		if got := classify(c.err, c.took); got != c.want {
			t.Errorf("classify(%v, %v) = %q, want %q", c.err, c.took, got, c.want)
		}
	}
}

func TestResultsRoundTrip(t *testing.T) {
	dir := t.TempDir()
	recs := []Record{
		{Family: "cage", Problem: 1, Seed: 1, Outcome: "ok", TimeS: 0.5, Waypoints: [][]float64{{0, 1}, {1, 1}}},
		{Family: "cage", Problem: 2, Seed: 1, Outcome: "error", TimeS: 0.1, Error: "boom"},
	}
	if err := writeRecords(filepath.Join(dir, "cage.jsonl"), recs); err != nil {
		t.Fatal(err)
	}
	if err := writeMeta(dir, Meta{Tier: "pr", RDK: "v1.19.0"}); err != nil {
		t.Fatal(err)
	}
	got, meta, err := ReadResults(dir)
	if err != nil {
		t.Fatal(err)
	}
	if !reflect.DeepEqual(got, recs) || meta.Tier != "pr" {
		t.Fatalf("got %+v %+v", got, meta)
	}
	if _, err := os.Stat(filepath.Join(dir, "meta.json")); err != nil {
		t.Fatal(err)
	}
}

func TestRunOneProblem(t *testing.T) {
	if testing.Short() {
		t.Skip("plans a real problem")
	}
	dir := t.TempDir()
	if err := Run(t.Context(), Tier{Name: "test", Problems: 1, Seeds: 1}, dir, []string{"table_pick"}, nil); err != nil {
		t.Fatal(err)
	}
	recs, _, err := ReadResults(dir)
	if err != nil {
		t.Fatal(err)
	}
	if len(recs) != 1 || recs[0].Outcome != "ok" || len(recs[0].Waypoints) < 2 {
		t.Fatalf("got %+v", recs)
	}
}
```

- [ ] **Step 2: Run to verify failure**

Run: `go test ./mbm -run 'TestClassify|TestResultsRoundTrip|TestRunOneProblem' 2>&1 | head -5`
Expected: build failure, `undefined: classify`.

- [ ] **Step 3: Implement**

`mbm/run.go`:

```go
package mbm

import (
	"bufio"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"runtime/debug"
	"strings"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan/armplanning"
)

// TimeoutS is the per-plan time limit, as in MBM's published runs.
const TimeoutS = 60.0

// Tier is how much of the problem set a run covers.
type Tier struct {
	Name     string
	Problems int // problems 1..Problems of each family
	Seeds    int // seeds 1..Seeds per problem
}

// Tiers: pr runs on every rdk PR; full is the nightly/release run, one attempt per problem.
var Tiers = map[string]Tier{
	"pr":   {Name: "pr", Problems: 10, Seeds: 3},
	"full": {Name: "full", Problems: ProblemsPerFamily, Seeds: 1},
}

// Record is one plan, written as one JSON line.
type Record struct {
	Family    string      `json:"family"`
	Problem   int         `json:"problem"`
	Seed      int         `json:"seed"`
	Outcome   string      `json:"outcome"` // ok | timeout | error
	TimeS     float64     `json:"time_s"`
	Error     string      `json:"error,omitempty"`
	Waypoints [][]float64 `json:"waypoints,omitempty"`
}

// Meta describes the machine and software a run used.
type Meta struct {
	Tier       string `json:"tier"`
	RDK        string `json:"rdk"`
	SHA        string `json:"motion_testing_sha"`
	CPU        string `json:"cpu"`
	Cores      int    `json:"cores"`
	GoMaxProcs int    `json:"gomaxprocs"`
	Host       string `json:"host"`
	Started    string `json:"started"`
}

// Run plans problems 1..tier.Problems of each family with seeds 1..tier.Seeds and writes
// <dir>/<family>.jsonl plus <dir>/meta.json. A family's file is replaced, not appended to.
// ReadResults tolerates a truncated last line only as an error, so a killed run is visible.
func Run(ctx context.Context, tier Tier, dir string, families []string, logger logging.Logger) error {
	if logger == nil {
		logger = logging.NewBlankLogger("mbm")
	}
	if err := os.MkdirAll(dir, 0o750); err != nil {
		return err
	}
	if err := writeMeta(dir, newMeta(ctx, tier.Name)); err != nil {
		return err
	}
	// Never load or save roadmaps on disk; a run must not depend on earlier runs.
	if err := os.Setenv("MOTION_ROADMAP_CACHE_DIR", ""); err != nil {
		return err
	}
	for _, family := range families {
		armplanning.ClearSeedCache()
		if err := runFamily(ctx, tier, filepath.Join(dir, family+".jsonl"), family, logger); err != nil {
			return err
		}
	}
	return nil
}

// runFamily writes each record as soon as it is planned, so a job killed mid-family (CI time
// limits) keeps everything planned so far.
func runFamily(ctx context.Context, tier Tier, path, family string, logger logging.Logger) (err error) {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	enc := json.NewEncoder(f) // unbuffered: each Encode is one write to the file
	for id := 1; id <= tier.Problems; id++ {
		p, err := Load(family, id)
		if err != nil {
			return err
		}
		for seed := 1; seed <= tier.Seeds; seed++ {
			rec := planOne(ctx, p, seed, logger)
			logger.Infof("%s %d seed %d: %s in %.3fs", family, id, seed, rec.Outcome, rec.TimeS)
			if err := enc.Encode(rec); err != nil {
				return err
			}
		}
	}
	return nil
}

func planOne(ctx context.Context, p *Problem, seed int, logger logging.Logger) Record {
	opts := armplanning.NewBasicPlannerOptions()
	opts.Timeout = TimeoutS
	opts.RandomSeed = seed
	start := time.Now()
	plan, _, err := armplanning.PlanMotion(ctx, logger, p.Request(opts))
	rec := Record{Family: p.Family, Problem: p.ID, Seed: seed, TimeS: time.Since(start).Seconds()}
	if err == nil {
		rec.Waypoints, err = plan.Trajectory().GetFrameInputs(armName)
	}
	rec.Outcome = classify(err, rec.TimeS)
	if err != nil {
		rec.Error = err.Error()
		rec.Waypoints = nil
	}
	return rec
}

// classify names a plan's outcome; a failure that used up the time limit is a timeout.
func classify(err error, tookS float64) string {
	switch {
	case err == nil:
		return "ok"
	case tookS >= 0.95*TimeoutS:
		return "timeout"
	default:
		return "error"
	}
}

func writeRecords(path string, recs []Record) (err error) {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	enc := json.NewEncoder(f)
	for _, r := range recs {
		if err := enc.Encode(r); err != nil {
			return err
		}
	}
	return nil
}

func writeMeta(dir string, m Meta) error {
	b, err := json.MarshalIndent(m, "", "  ")
	if err != nil {
		return err
	}
	return os.WriteFile(filepath.Join(dir, "meta.json"), b, 0o600)
}

// ReadResults reads every <family>.jsonl in dir, in Families order, and meta.json.
func ReadResults(dir string) ([]Record, Meta, error) {
	var meta Meta
	b, err := os.ReadFile(filepath.Join(dir, "meta.json"))
	if err != nil {
		return nil, meta, err
	}
	if err := json.Unmarshal(b, &meta); err != nil {
		return nil, meta, err
	}
	var recs []Record
	var paths []string // Families order, so reports are stable
	for _, family := range Families {
		path := filepath.Join(dir, family+".jsonl")
		if _, err := os.Stat(path); err == nil {
			paths = append(paths, path)
		}
	}
	if len(paths) == 0 {
		return nil, meta, fmt.Errorf("no results in %s", dir)
	}
	for _, path := range paths {
		got, err := readRecords(path)
		if err != nil {
			return nil, meta, err
		}
		recs = append(recs, got...)
	}
	return recs, meta, nil
}

func readRecords(path string) (recs []Record, err error) {
	f, err := os.Open(path) //nolint:gosec // path is built from the results dir and a family name
	if err != nil {
		return nil, err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 0, 1<<20), 64<<20) // waypoint lines can be long
	for sc.Scan() {
		var r Record
		if err := json.Unmarshal(sc.Bytes(), &r); err != nil {
			return nil, fmt.Errorf("%s: %w", path, err)
		}
		recs = append(recs, r)
	}
	return recs, sc.Err()
}

func newMeta(ctx context.Context, tier string) Meta {
	m := Meta{
		Tier: tier, RDK: rdkVersion(), SHA: gitSHA(ctx), CPU: cpuModel(ctx),
		Cores: runtime.NumCPU(), GoMaxProcs: runtime.GOMAXPROCS(0),
		Started: time.Now().UTC().Format(time.RFC3339),
	}
	m.Host, _ = os.Hostname()
	return m
}

func rdkVersion() string {
	info, ok := debug.ReadBuildInfo()
	if !ok {
		return "unknown"
	}
	for _, d := range info.Deps {
		if d.Path == "go.viam.com/rdk" {
			if d.Replace != nil {
				return strings.TrimSpace(d.Version + " => " + d.Replace.Path + " " + d.Replace.Version)
			}
			return d.Version
		}
	}
	return "unknown"
}

func gitSHA(ctx context.Context) string {
	out, err := exec.CommandContext(ctx, "git", "rev-parse", "--short", "HEAD").Output()
	if err != nil {
		return "unknown"
	}
	return strings.TrimSpace(string(out))
}

func cpuModel(ctx context.Context) string {
	if b, err := os.ReadFile("/proc/cpuinfo"); err == nil {
		for _, line := range strings.Split(string(b), "\n") {
			if k, v, ok := strings.Cut(line, ":"); ok && strings.TrimSpace(k) == "model name" {
				return strings.TrimSpace(v)
			}
		}
	}
	if out, err := exec.CommandContext(ctx, "sysctl", "-n", "machdep.cpu.brand_string").Output(); err == nil {
		return strings.TrimSpace(string(out))
	}
	return runtime.GOARCH
}
```

- [ ] **Step 4: Run tests**

Run: `go test ./mbm -run 'TestClassify|TestResultsRoundTrip|TestRunOneProblem' -v`
Expected: PASS. `TestRunOneProblem` plans one real problem; if its outcome isn't `ok`, print `recs[0].Error` and investigate before moving on (it means the request is malformed, not that the planner is slow: `table_pick` problem 1 is easy).

- [ ] **Step 5: Commit**

```bash
git add mbm/run.go mbm/run_test.go
git commit -m "mbm: plan problems and record results as JSON lines"
```

---

### Task 6: Metrics and the fine collision re-check

**Files:**
- Create: `mbm/metrics.go`
- Test: `mbm/metrics_test.go`; remove the TEMP stubs from `mbm/load_test.go`

- [ ] **Step 1: Write the failing tests**

`mbm/metrics_test.go`:

```go
package mbm

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/spatialmath"
)

func TestSmoothness(t *testing.T) {
	if got := smoothness([][]float64{{0, 0}, {1, 0}, {2, 0}}); got != 0 {
		t.Fatalf("straight path smoothness = %v, want 0", got)
	}
	// Right angle with unit segments: angle pi/2, k = 2*(pi/2)/(1+1) = pi/2, s = k^2.
	got := smoothness([][]float64{{0, 0}, {1, 0}, {1, 1}})
	if want := math.Pi * math.Pi / 4; math.Abs(got-want) > 1e-9 {
		t.Fatalf("right angle smoothness = %v, want %v", got, want)
	}
}

func TestSucceededWithin(t *testing.T) {
	s := Scored{Record: Record{Outcome: "ok", TimeS: 1.5}}
	if s.SucceededWithin(1) || !s.SucceededWithin(5) {
		t.Fatal("1.5 s plan: want fail @1s, pass @5s")
	}
	s.Outcome = "invalid"
	if s.SucceededWithin(60) {
		t.Fatal("invalid plan counted as success")
	}
}

// A segment whose endpoints are clear but which sweeps through a 1 mm wall must fail the re-check.
func TestRecheckCatchesThinWall(t *testing.T) {
	ctx := t.Context()
	logger := logging.NewBlankLogger("test")
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	base := []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	start := append([]float64{}, base...)
	start[0] = -0.6
	goal := append([]float64{}, base...)
	goal[0] = 0.6
	ee, err := model.Transform(base)
	if err != nil {
		t.Fatal(err)
	}
	// Wall at the end effector's mid-sweep position, 1 mm thin along the sweep direction
	// (tangent to the circle about the base's z-axis), 100 mm along the radius and z.
	theta := math.Atan2(ee.Point().Y, ee.Point().X)
	wallPose := spatialmath.NewPose(ee.Point(), &spatialmath.R4AA{Theta: theta, RZ: 1})
	wall, err := spatialmath.NewBox(wallPose, r3.Vector{X: 100, Y: 1, Z: 100}, "wall")
	if err != nil {
		t.Fatal(err)
	}
	fs, err := pandaFS()
	if err != nil {
		t.Fatal(err)
	}
	obstacles := []spatialmath.Geometry{wall}
	fromStart, err := newChecker(&Problem{Start: start, Goal: goal, Obstacles: obstacles, FS: fs}, logger)
	if err != nil {
		t.Fatal(err)
	}
	// A checker ignores collisions present at its seed, so each end is checked from the other.
	fromGoal, err := newChecker(&Problem{Start: goal, Goal: start, Obstacles: obstacles, FS: fs}, logger)
	if err != nil {
		t.Fatal(err)
	}
	if err := fromGoal.check(ctx, start); err != nil {
		t.Fatalf("test setup: start collides: %v", err)
	}
	if err := fromStart.check(ctx, goal); err != nil {
		t.Fatalf("test setup: goal collides: %v", err)
	}
	if ok, _ := fromStart.pathClear(ctx, [][]float64{start, goal}); ok {
		t.Fatal("re-check passed a path through a 1 mm wall")
	}
}
```

Delete the `// TEMP until Task 6.` stubs **and the `"context"` import** from `mbm/load_test.go`.

- [ ] **Step 2: Run to verify failure**

Run: `go test ./mbm -run 'TestSmoothness|TestSucceededWithin|TestRecheck' 2>&1 | head -5`
Expected: build failure, `undefined: smoothness`.

- [ ] **Step 3: Implement**

In `mbm/load.go`, factor the frame system out of `Load` (replace the `model, err := pandaModel() ... AddFrame ...` block with `if p.FS, err = pandaFS(); err != nil { return nil, err }`) and add:

```go
// pandaFS is a frame system holding only the Panda, at the world origin as in MBM.
func pandaFS() (*referenceframe.FrameSystem, error) {
	model, err := pandaModel()
	if err != nil {
		return nil, err
	}
	fs := referenceframe.NewEmptyFrameSystem("mbm")
	if err := fs.AddFrame(model, fs.World()); err != nil {
		return nil, err
	}
	return fs, nil
}
```

`mbm/metrics.go`:

```go
package mbm

import (
	"context"
	"fmt"
	"math"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// recheckStepRad is the largest joint move between re-check samples. The planner already checks
// at joint range / 1000 (about 0.44 degrees on the Panda), so the re-check must be clearly finer.
const recheckStepRad = 0.1 * math.Pi / 180

// Scored is a Record plus its metrics. Outcome becomes "invalid" when the planner reported
// success but the re-check found a collision.
type Scored struct {
	Record
	JointLength float64 // rad, sum of L2 between waypoints
	EELengthMm  float64 // end-effector travel along the densified path
	Smoothness  float64 // OMPL's definition, over the waypoints
	Collision   string  // first re-check violation, if any
}

// SucceededWithin reports whether the plan succeeded, passed the re-check, and took at most limitS.
func (s Scored) SucceededWithin(limitS float64) bool {
	return s.Outcome == "ok" && s.TimeS <= limitS
}

// Score computes metrics for every record. Problems are loaded once each.
func Score(ctx context.Context, recs []Record, logger logging.Logger) ([]Scored, error) {
	if logger == nil {
		logger = logging.NewBlankLogger("mbm-score")
	}
	model, err := pandaModel()
	if err != nil {
		return nil, err
	}
	checkers := map[string]*checker{}
	out := make([]Scored, 0, len(recs))
	for _, r := range recs {
		s := Scored{Record: r}
		if r.Outcome != "ok" {
			out = append(out, s)
			continue
		}
		key := fmt.Sprintf("%s/%d", r.Family, r.Problem)
		c := checkers[key]
		if c == nil {
			p, err := Load(r.Family, r.Problem)
			if err != nil {
				return nil, err
			}
			if c, err = newChecker(p, logger); err != nil {
				return nil, fmt.Errorf("%s: %w", key, err)
			}
			checkers[key] = c
		}
		ok, violation := c.pathClear(ctx, r.Waypoints)
		dense := densify(r.Waypoints)
		if !ok {
			s.Outcome = "invalid"
			s.Collision = violation
		}
		for i := 1; i < len(r.Waypoints); i++ {
			s.JointLength += referenceframe.InputsL2Distance(r.Waypoints[i-1], r.Waypoints[i])
		}
		s.Smoothness = smoothness(r.Waypoints)
		poses := make([]spatialmath.Pose, 0, len(dense))
		for _, q := range dense {
			pose, err := model.Transform(q)
			if err != nil {
				return nil, fmt.Errorf("%s: forward kinematics: %w", key, err)
			}
			poses = append(poses, pose)
		}
		s.EELengthMm = spatialmath.PathLengthMm(poses)
		out = append(out, s)
	}
	return out, nil
}

// checker re-checks configurations against one problem's obstacles with a 0 mm buffer.
type checker struct {
	c  *motionplan.ConstraintChecker
	fs *referenceframe.FrameSystem
}

func newChecker(p *Problem, logger logging.Logger) (*checker, error) {
	startIn := referenceframe.FrameSystemInputs{armName: p.Start}
	start := startIn.ToLinearInputs()
	startPoses, err := start.ComputePoses(p.FS)
	if err != nil {
		return nil, err
	}
	goalPoses, err := referenceframe.FrameSystemInputs{armName: p.Goal}.ToLinearInputs().ComputePoses(p.FS)
	if err != nil {
		return nil, err
	}
	// The frame system holds only the arm, so every robot geometry moves; none are static.
	geoms, err := referenceframe.FrameSystemGeometries(p.FS, startIn)
	if err != nil {
		return nil, err
	}
	var moving []spatialmath.Geometry
	for _, gif := range geoms {
		moving = append(moving, gif.Geometries()...)
	}
	c, err := motionplan.NewConstraintChecker(
		0, p.constraints(), startPoses, goalPoses, p.FS,
		moving, nil, map[string]bool{armName: true}, start,
		referenceframe.NewGeometriesInFrame(referenceframe.World, p.Obstacles),
		logger, nil,
	)
	if err != nil {
		return nil, err
	}
	return &checker{c: c, fs: p.FS}, nil
}

// check returns a non-nil error when configuration q violates a collision constraint.
func (c *checker) check(ctx context.Context, q []float64) error {
	state := &motionplan.StateFS{
		Configuration: referenceframe.FrameSystemInputs{armName: q}.ToLinearInputs(),
		FS:            c.fs,
	}
	_, err := c.c.CheckStateFSConstraints(ctx, state)
	return err
}

// pathClear densifies path and checks every sample; it returns the first violation.
func (c *checker) pathClear(ctx context.Context, path [][]float64) (bool, string) {
	for _, q := range densify(path) {
		if err := c.check(ctx, q); err != nil {
			return false, err.Error()
		}
	}
	return true, ""
}

// densify inserts linear joint-space samples so no joint moves more than recheckStepRad between
// consecutive configurations. Already-dense paths pass through unchanged.
func densify(path [][]float64) [][]float64 {
	if len(path) == 0 {
		return nil
	}
	out := [][]float64{path[0]}
	for i := 1; i < len(path); i++ {
		a, b := path[i-1], path[i]
		var maxd float64
		for j := range a {
			maxd = math.Max(maxd, math.Abs(b[j]-a[j]))
		}
		n := max(1, int(math.Ceil(maxd/recheckStepRad)))
		for k := 1; k <= n; k++ {
			t := float64(k) / float64(n)
			q := make([]float64, len(a))
			for j := range a {
				q[j] = a[j] + t*(b[j]-a[j])
			}
			out = append(out, q)
		}
	}
	return out
}

// smoothness is OMPL's PathGeometric::smoothness: for each triple of waypoints, the turning angle
// over the mean segment length, squared and summed. 0 for straight paths and paths under 3 points.
func smoothness(path [][]float64) float64 {
	var s float64
	for i := 2; i < len(path); i++ {
		a := referenceframe.InputsL2Distance(path[i-2], path[i-1])
		b := referenceframe.InputsL2Distance(path[i-1], path[i])
		c := referenceframe.InputsL2Distance(path[i-2], path[i])
		if a < 1e-9 || b < 1e-9 {
			continue
		}
		cos := (a*a + b*b - c*c) / (2 * a * b)
		if cos <= -1 || cos >= 1 {
			continue // straight (or exact reversal, which OMPL also skips)
		}
		k := 2 * (math.Pi - math.Acos(cos)) / (a + b)
		s += k * k
	}
	return s
}
```

- [ ] **Step 4: Run tests**

Run: `go test ./mbm -v 2>&1 | tail -20`
Expected: all PASS, including `TestStartAndGoalCollisionFree` from Task 4. If that one fails for a family:
- one obstacle per failure near the arm → check the conversion (quaternion order, cylinder `[height, radius]`, m→mm);
- arm-link vs arm-link → an allowed pair is missing or mislabelled; print `p.Allowed` and the geometry labels.
`TestRecheckCatchesThinWall` was verified with this geometry (both ends clear, the path flags `arm:panda_hand`); if its setup checks fail, don't widen the sweep until they pass blindly: print the violation and check which link hits what.

- [ ] **Step 5: Commit**

```bash
git add mbm/load.go mbm/load_test.go mbm/metrics.go mbm/metrics_test.go
git commit -m "mbm: score plans and re-check paths at 0.1 degree steps"
```

---

### Task 7: Reports and the regression rule

**Files:**
- Create: `mbm/report.go`
- Test: `mbm/report_test.go`

- [ ] **Step 1: Write the failing tests**

`mbm/report_test.go`:

```go
package mbm

import (
	"slices"
	"strings"
	"testing"
)

func TestSummarize(t *testing.T) {
	ok := func(time float64) Scored {
		return Scored{Record: Record{Family: "cage", Outcome: "ok", TimeS: time}, JointLength: 2}
	}
	scored := []Scored{ok(0.5), ok(2), ok(10), {Record: Record{Family: "cage", Outcome: "timeout", TimeS: 60}},
		{Record: Record{Family: "cage", Outcome: "invalid", TimeS: 1}}}
	sums := Summarize(scored)
	if len(sums) != 1 {
		t.Fatalf("got %d summaries", len(sums))
	}
	s := sums[0]
	if s.Plans != 5 || s.Success1 != 0.2 || s.Success5 != 0.4 || s.Success60 != 0.6 || s.Invalid != 1 {
		t.Fatalf("got %+v", s)
	}
	if s.MedianOkS != 2 {
		t.Fatalf("median = %v, want 2", s.MedianOkS)
	}
}

func TestRegressions(t *testing.T) {
	base := FamilySummary{Family: "cage", Success60: 0.95, MedianOkS: 0.100, JointLength: 4}
	cases := []struct {
		name      string
		mod       FamilySummary
		judgeTime bool
		want      []string
	}{
		{"same", base, true, nil},
		{"success drop 3 points", FamilySummary{Success60: 0.92, MedianOkS: 0.1, JointLength: 4}, true, []string{"success"}},
		{"success drop 1 point", FamilySummary{Success60: 0.94, MedianOkS: 0.1, JointLength: 4}, true, nil},
		{"time +20% and +20 ms", FamilySummary{Success60: 0.95, MedianOkS: 0.120, JointLength: 4}, true, []string{"median time"}},
		{"time +20% but on pr tier", FamilySummary{Success60: 0.95, MedianOkS: 0.120, JointLength: 4}, false, nil},
		{"time +20% but only +2 ms", FamilySummary{Success60: 0.95, MedianOkS: 0.012}, true, nil},
		{"path +6%", FamilySummary{Success60: 0.95, MedianOkS: 0.1, JointLength: 4.24}, true, []string{"path length"}},
		{"invalid", FamilySummary{Success60: 0.95, MedianOkS: 0.1, JointLength: 4, Invalid: 1}, false, []string{"invalid paths"}},
	}
	for _, c := range cases {
		b := base
		if c.name == "time +20% but only +2 ms" {
			b.MedianOkS = 0.010
			b.JointLength = 0
		}
		if got := regressions(b, c.mod, c.judgeTime); !slices.Equal(got, c.want) {
			t.Errorf("%s: got %v, want %v", c.name, got, c.want)
		}
	}
}

func TestMarkdownMentionsWarmCaches(t *testing.T) {
	md := Markdown(Meta{Tier: "full", RDK: "v1.19.0"}, Summarize([]Scored{{Record: Record{Family: "cage", Outcome: "ok", TimeS: 1}}}))
	for _, want := range []string{"cage", "v1.19.0", "warm"} {
		if !strings.Contains(md, want) {
			t.Errorf("markdown missing %q:\n%s", want, md)
		}
	}
}
```

- [ ] **Step 2: Run to verify failure**

Run: `go test ./mbm -run 'TestSummarize|TestRegressions|TestMarkdown' 2>&1 | head -5`
Expected: build failure, `undefined: Summarize`.

- [ ] **Step 3: Implement**

`mbm/report.go`:

```go
package mbm

import (
	"fmt"
	"strings"

	"github.com/montanaflynn/stats"
)

// FamilySummary aggregates one family's scored plans. Times and path metrics are over
// successful plans only, as MBM and VAMP report them; the success fractions carry failures.
type FamilySummary struct {
	Family                       string
	Plans, Invalid               int
	Success1, Success5, Success60 float64 // fraction of plans
	MeanOkS, MedianOkS, P95OkS   float64
	JointLength, EELengthMm      float64 // medians
	Smoothness                   float64 // median
}

// Summarize groups scored plans by family, in Families order.
func Summarize(scored []Scored) []FamilySummary {
	byFamily := map[string][]Scored{}
	for _, s := range scored {
		byFamily[s.Family] = append(byFamily[s.Family], s)
	}
	var out []FamilySummary
	for _, family := range Families {
		if plans, ok := byFamily[family]; ok {
			out = append(out, summarize(family, plans))
		}
	}
	return out
}

func summarize(family string, plans []Scored) FamilySummary {
	s := FamilySummary{Family: family, Plans: len(plans)}
	var times, joint, ee, smooth stats.Float64Data
	for _, p := range plans {
		if p.Outcome == "invalid" {
			s.Invalid++
		}
		if p.SucceededWithin(1) {
			s.Success1++
		}
		if p.SucceededWithin(5) {
			s.Success5++
		}
		if p.SucceededWithin(TimeoutS) {
			s.Success60++
			times = append(times, p.TimeS)
			joint = append(joint, p.JointLength)
			ee = append(ee, p.EELengthMm)
			smooth = append(smooth, p.Smoothness)
		}
	}
	n := float64(len(plans))
	s.Success1, s.Success5, s.Success60 = s.Success1/n, s.Success5/n, s.Success60/n
	// stats returns an error only for empty input; zero is the right value then.
	s.MeanOkS, _ = stats.Mean(times)
	s.MedianOkS, _ = stats.Median(times)
	s.P95OkS, _ = stats.Percentile(times, 95)
	s.JointLength, _ = stats.Median(joint)
	s.EELengthMm, _ = stats.Median(ee)
	s.Smoothness, _ = stats.Median(smooth)
	return s
}

const tableHeader = "| Family | Plans | Success @1s | @5s | @60s " +
	"| Median time (ms) | p95 time (ms) | Mean time (ms) " +
	"| Joint length (rad) | EE length (mm) | Smoothness | Invalid |\n" +
	"| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n"

// Markdown renders one run's summaries.
func Markdown(meta Meta, sums []FamilySummary) string {
	var b strings.Builder
	fmt.Fprintf(&b, "## MotionBenchMaker (Panda), tier `%s`\n\n", meta.Tier)
	fmt.Fprintf(&b, "rdk %s · motion-testing %s · %s, %d cores (GOMAXPROCS %d) · started %s\n\n",
		meta.RDK, meta.SHA, meta.CPU, meta.Cores, meta.GoMaxProcs, meta.Started)
	b.WriteString("Times and path metrics are over successful plans. Problems in a family run in a fixed order in one process, " +
		"so armplanning's in-process roadmap is warm after the first problem; MBM and VAMP numbers are cold per problem.\n\n")
	b.WriteString(tableHeader)
	for _, s := range sums {
		fmt.Fprintf(&b, "| %s | %d | %s | %s | %s | %.1f | %.1f | %.1f | %.2f | %.0f | %.3f | %d |\n",
			s.Family, s.Plans, pct(s.Success1), pct(s.Success5), pct(s.Success60),
			s.MedianOkS*1000, s.P95OkS*1000, s.MeanOkS*1000, s.JointLength, s.EELengthMm, s.Smoothness, s.Invalid)
	}
	return b.String()
}

// Compare renders baseline vs modified per family and reports whether any family regressed.
// Time is judged only on the full tier: shared CI runners are too noisy for pr-tier timing.
func Compare(baseMeta, modMeta Meta, base, mod []FamilySummary) (string, bool) {
	judgeTime := modMeta.Tier == "full"
	baseByFamily := map[string]FamilySummary{}
	for _, s := range base {
		baseByFamily[s.Family] = s
	}
	var b strings.Builder
	fmt.Fprintf(&b, "## MotionBenchMaker (Panda): %s vs %s, tier `%s`\n\n", baseMeta.RDK, modMeta.RDK, modMeta.Tier)
	if !judgeTime {
		b.WriteString("Times are shown but not judged on this tier.\n\n")
	}
	b.WriteString("| Family | Success @60s | Median time (ms) | Joint length (rad) | Invalid | Flags |\n| --- | ---: | ---: | ---: | ---: | --- |\n")
	regressed := false
	for _, m := range mod {
		bs, ok := baseByFamily[m.Family]
		if !ok {
			continue
		}
		flags := regressions(bs, m, judgeTime)
		regressed = regressed || len(flags) > 0
		fmt.Fprintf(&b, "| %s | %s → %s | %.1f → %.1f | %.2f → %.2f | %d → %d | %s |\n",
			m.Family, pct(bs.Success60), pct(m.Success60), bs.MedianOkS*1000, m.MedianOkS*1000,
			bs.JointLength, m.JointLength, bs.Invalid, m.Invalid, strings.Join(flags, ", "))
	}
	return b.String(), regressed
}

// regressions applies the spec's rule: success down more than 2 points; median time up more than
// 10% and more than 5 ms (when judged); joint path length up more than 5%; any invalid path.
func regressions(base, mod FamilySummary, judgeTime bool) []string {
	var r []string
	if (base.Success60-mod.Success60)*100 > 2+1e-9 {
		r = append(r, "success")
	}
	if judgeTime && mod.MedianOkS > base.MedianOkS*1.10 && mod.MedianOkS-base.MedianOkS > 0.005 {
		r = append(r, "median time")
	}
	if base.JointLength > 0 && mod.JointLength > base.JointLength*1.05 {
		r = append(r, "path length")
	}
	if mod.Invalid > 0 {
		r = append(r, "invalid paths")
	}
	return r
}

func pct(f float64) string { return fmt.Sprintf("%.0f%%", f*100) }
```

- [ ] **Step 4: Run tests**

Run: `go test ./mbm -run 'TestSummarize|TestRegressions|TestMarkdown' -v`
Expected: PASS. (`TestSummarize` compares floats exactly: 1/5 = 0.2, 2/5 = 0.4, 3/5 = 0.6 are exact enough in float64 division; if not, compare with a 1e-9 tolerance.)

- [ ] **Step 5: Commit**

```bash
git add mbm/report.go mbm/report_test.go
git commit -m "mbm: per-family reports and the regression rule"
```

---

### Task 8: OMPL benchmark log export

**Files:**
- Create: `mbm/ompllog.go`
- Test: `mbm/ompllog_test.go`

Format reference: OMPL "Benchmark log file format" (https://ompl.kavrakilab.org/benchmark.html). One file per family; experiment = family, one planner.

- [ ] **Step 1: Write the failing golden test**

`mbm/ompllog_test.go`:

```go
package mbm

import (
	"strings"
	"testing"
)

func TestOMPLLog(t *testing.T) {
	meta := Meta{Tier: "full", RDK: "v1.19.0", SHA: "abc1234", Host: "bench", Started: "2026-12-11T00:00:00Z"}
	scored := []Scored{
		{Record: Record{Family: "cage", Problem: 1, Seed: 1, Outcome: "ok", TimeS: 0.25}, JointLength: 3.5, Smoothness: 0.125, EELengthMm: 800},
		{Record: Record{Family: "cage", Problem: 2, Seed: 1, Outcome: "timeout", TimeS: 60}},
		{Record: Record{Family: "cage", Problem: 3, Seed: 1, Outcome: "invalid", TimeS: 1.5}, JointLength: 2, Smoothness: 0.5, EELengthMm: 400},
	}
	var b strings.Builder
	if err := WriteOMPLLog(&b, "cage", meta, scored); err != nil {
		t.Fatal(err)
	}
	want := `OMPL version 1.6.0
Experiment mbm_cage_panda
Running on bench
Starting at 2026-12-11T00:00:00Z
<<<|
MotionBenchMaker cage (Panda), motion-testing tier full, rdk v1.19.0, motion-testing abc1234
|>>>
<<<|
viam_armplanning: rdk default PlannerOptions, timeout 60 s
|>>>
1 is the random seed
60 seconds per run
-1 MB per run
3 runs per planner
61.75 seconds spent to collect the data
0 enum types
1 planners
viam_armplanning
0 common properties
7 properties for each run
time REAL
solved BOOLEAN
solution length REAL
solution smoothness REAL
ee path length mm REAL
invalid BOOLEAN
problem INTEGER
3 runs
0.25; 1; 3.5; 0.125; 800; 0; 1; 
60; 0; ; ; ; 0; 2; 
1.5; 0; 2; 0.5; 400; 1; 3; 
.
`
	if b.String() != want {
		t.Fatalf("got:\n%s\nwant:\n%s", b.String(), want)
	}
}
```

The first line is `OMPL version 1.6.0` because `ompl_benchmark_statistics.py` reads the version from it; the real provenance is in the experiment description. Step 4 checks that the script accepts the file.

- [ ] **Step 2: Run to verify failure**

Run: `go test ./mbm -run TestOMPLLog 2>&1 | head -5`
Expected: build failure, `undefined: WriteOMPLLog`.

- [ ] **Step 3: Implement**

`mbm/ompllog.go`:

```go
package mbm

import (
	"fmt"
	"io"
	"strconv"
	"strings"
)

// omplProperties are the per-run properties, OMPL's names first so Planner Arena plots them.
var omplProperties = []string{
	"time REAL", "solved BOOLEAN", "solution length REAL", "solution smoothness REAL",
	"ee path length mm REAL", "invalid BOOLEAN", "problem INTEGER",
}

// WriteOMPLLog writes one family's plans in OMPL's benchmark log format. ompl_benchmark_statistics.py
// turns these files into a Planner Arena database. Unsolved runs leave length fields empty.
func WriteOMPLLog(w io.Writer, family string, meta Meta, scored []Scored) error {
	var runs []Scored
	var total float64
	for _, s := range scored {
		if s.Family == family {
			runs = append(runs, s)
			total += s.TimeS
		}
	}
	var b strings.Builder
	b.WriteString("OMPL version 1.6.0\n")
	fmt.Fprintf(&b, "Experiment mbm_%s_panda\n", family)
	fmt.Fprintf(&b, "Running on %s\n", meta.Host)
	fmt.Fprintf(&b, "Starting at %s\n", meta.Started)
	fmt.Fprintf(&b, "<<<|\nMotionBenchMaker %s (Panda), motion-testing tier %s, rdk %s, motion-testing %s\n|>>>\n",
		family, meta.Tier, meta.RDK, meta.SHA)
	b.WriteString("<<<|\nviam_armplanning: rdk default PlannerOptions, timeout 60 s\n|>>>\n")
	b.WriteString("1 is the random seed\n")
	fmt.Fprintf(&b, "%s seconds per run\n", num(TimeoutS))
	b.WriteString("-1 MB per run\n")
	fmt.Fprintf(&b, "%d runs per planner\n", len(runs))
	fmt.Fprintf(&b, "%s seconds spent to collect the data\n", num(total))
	b.WriteString("0 enum types\n1 planners\nviam_armplanning\n0 common properties\n")
	fmt.Fprintf(&b, "%d properties for each run\n", len(omplProperties))
	for _, p := range omplProperties {
		b.WriteString(p + "\n")
	}
	fmt.Fprintf(&b, "%d runs\n", len(runs))
	for _, s := range runs {
		solved := s.Outcome == "ok"
		hasPath := s.Outcome == "ok" || s.Outcome == "invalid"
		fields := []string{
			num(s.TimeS), boolNum(solved),
			ifPath(hasPath, s.JointLength), ifPath(hasPath, s.Smoothness), ifPath(hasPath, s.EELengthMm),
			boolNum(s.Outcome == "invalid"), strconv.Itoa(s.Problem),
		}
		b.WriteString(strings.Join(fields, "; ") + "; \n")
	}
	b.WriteString(".\n")
	_, err := io.WriteString(w, b.String())
	return err
}

func num(f float64) string { return strconv.FormatFloat(f, 'g', -1, 64) }

func boolNum(v bool) string {
	if v {
		return "1"
	}
	return "0"
}

func ifPath(has bool, f float64) string {
	if !has {
		return ""
	}
	return num(f)
}
```

The seed line says `1`: the full tier runs seed 1. If a pr-tier run is exported, the `problem` column repeats per seed; that's acceptable for local inspection.

- [ ] **Step 4: Run the test, then check the file against OMPL's own script**

Run: `go test ./mbm -run TestOMPLLog -v` → PASS.

Then validate against the real parser (the test above passes against our own expectation, not OMPL's):

```bash
SCR=/private/tmp/claude-501/s/232849011374/scratchpad/ompl
gh repo clone ompl/ompl $SCR/repo -- --depth 1 && cp $SCR/repo/scripts/ompl_benchmark_statistics.py $SCR/
```

Temporarily add `os.WriteFile("/private/tmp/claude-501/s/232849011374/scratchpad/ompl/cage.log", []byte(b.String()), 0o644)` at the end of `TestOMPLLog`, run it, remove the line, then:

```bash
cd $SCR && python3 ompl_benchmark_statistics.py cage.log -d test.db && sqlite3 test.db "select count(*) from runs; select name from plannerConfigs;"
```

Expected: `3` and `viam_armplanning`. If the script rejects the file, adjust `WriteOMPLLog` to what the script parses (read its `readBenchmarkLog` function), update the golden string, and re-run. Do not commit the downloaded script.

- [ ] **Step 5: Commit**

```bash
git add mbm/ompllog.go mbm/ompllog_test.go
git commit -m "mbm: export results in OMPL benchmark log format"
```

---

### Task 9: `cmd-mbm` CLI

**Files:**
- Create: `cmd-mbm/main.go`

- [ ] **Step 1: Implement**

`cmd-mbm/main.go`:

```go
// Command cmd-mbm runs and reports the MotionBenchMaker benchmark.
//
//	cmd-mbm run [--tier=pr|full] [--family=F] [-v] <name>   plan into results/mbm/<name>
//	cmd-mbm report <name> [<modified>]                      markdown to stdout and results/mbm/<last>/mbm.md
//	cmd-mbm ompl-log <name>                                 results/mbm/<name>/ompl/<family>.log
//
// report exits 1 when a comparison flags a regression.
package main

import (
	"context"
	"flag"
	"fmt"
	"os"
	"path/filepath"

	"go.viam.com/rdk/logging"

	"go.viam.com/motiontesting/mbm"
)

func main() {
	if err := realMain(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
}

func resultsDir(name string) string { return filepath.Join("results", "mbm", name) }

func realMain() error {
	if len(os.Args) < 2 {
		return fmt.Errorf("usage: cmd-mbm run|report|ompl-log ...")
	}
	ctx := context.Background()
	fset := flag.NewFlagSet(os.Args[1], flag.ExitOnError)
	tierName := fset.String("tier", "pr", "pr or full")
	family := fset.String("family", "", "run only this family")
	verbose := fset.Bool("v", false, "log every plan")
	if err := fset.Parse(os.Args[2:]); err != nil {
		return err
	}
	args := fset.Args()

	switch os.Args[1] {
	case "run":
		if len(args) != 1 {
			return fmt.Errorf("run needs a name")
		}
		tier, ok := mbm.Tiers[*tierName]
		if !ok {
			return fmt.Errorf("unknown tier %q", *tierName)
		}
		families := mbm.Families
		if *family != "" {
			families = []string{*family}
		}
		var logger logging.Logger
		if *verbose {
			logger = logging.NewLogger("mbm")
		}
		return mbm.Run(ctx, tier, resultsDir(args[0]), families, logger)

	case "report":
		if len(args) < 1 || len(args) > 2 {
			return fmt.Errorf("report needs one or two names")
		}
		var metas []mbm.Meta
		var sums [][]mbm.FamilySummary
		for _, name := range args {
			recs, meta, err := mbm.ReadResults(resultsDir(name))
			if err != nil {
				return err
			}
			scored, err := mbm.Score(ctx, recs, nil)
			if err != nil {
				return err
			}
			metas = append(metas, meta)
			sums = append(sums, mbm.Summarize(scored))
		}
		md := mbm.Markdown(metas[0], sums[0])
		regressed := false
		if len(args) == 2 {
			md, regressed = mbm.Compare(metas[0], metas[1], sums[0], sums[1])
			md += "\n" + mbm.Markdown(metas[1], sums[1])
		}
		if _, err := os.Stdout.WriteString(md); err != nil {
			return err
		}
		if err := os.WriteFile(filepath.Join(resultsDir(args[len(args)-1]), "mbm.md"), []byte(md), 0o600); err != nil {
			return err
		}
		if regressed {
			os.Exit(1)
		}
		return nil

	case "ompl-log":
		if len(args) != 1 {
			return fmt.Errorf("ompl-log needs a name")
		}
		recs, meta, err := mbm.ReadResults(resultsDir(args[0]))
		if err != nil {
			return err
		}
		scored, err := mbm.Score(ctx, recs, nil)
		if err != nil {
			return err
		}
		dir := filepath.Join(resultsDir(args[0]), "ompl")
		if err := os.MkdirAll(dir, 0o750); err != nil {
			return err
		}
		for _, s := range mbm.Summarize(scored) {
			f, err := os.Create(filepath.Join(dir, s.Family+".log"))
			if err != nil {
				return err
			}
			err = mbm.WriteOMPLLog(f, s.Family, meta, scored)
			if cerr := f.Close(); err == nil {
				err = cerr
			}
			if err != nil {
				return err
			}
		}
		return nil
	}
	return fmt.Errorf("unknown command %q", os.Args[1])
}
```

- [ ] **Step 2: Smoke test end to end on one family**

```bash
go build ./... && go vet ./...
go run ./cmd-mbm run --tier=pr --family=table_pick smoke && ls results/mbm/smoke
go run ./cmd-mbm report smoke
go run ./cmd-mbm report smoke smoke; echo "exit $?"
go run ./cmd-mbm ompl-log smoke && ls results/mbm/smoke/ompl
```

Expected: `meta.json table_pick.jsonl`; a markdown table with a `table_pick` row (30 plans); the comparison exits `0` with empty Flags (unless a plan is invalid, which is a finding to investigate, not to suppress); `table_pick.log`.

- [ ] **Step 3: Lint and commit**

Run `make lint` and fix every finding in the new code (see the lint list under "Facts"); don't touch pre-existing findings elsewhere.

```bash
git add cmd-mbm/main.go mbm
git commit -m "cmd-mbm: run, report and export the MotionBenchMaker benchmark"
```

---

### Task 10: Fork CI workflows

**Files:**
- Create: `mbm/ci/use-rdk.sh`, `.github/workflows/mbm-compare.yml`, `.github/workflows/mbm-nightly.yml`

- [ ] **Step 1: Script to point go.mod at an rdk ref**

`mbm/ci/use-rdk.sh`:

```bash
#!/usr/bin/env bash
# Point go.mod's go.viam.com/rdk at a git ref (branch, tag or SHA) of viamrobotics/rdk.
# Restore with: git checkout go.mod go.sum
set -euo pipefail
ref="${1:?usage: use-rdk.sh <rdk ref>}"
dir="${RUNNER_TEMP:-$(mktemp -d)}/rdk-${ref//\//-}"
if [ ! -d "$dir" ]; then
  git clone --quiet --filter=blob:none https://github.com/viamrobotics/rdk "$dir"
fi
git -C "$dir" checkout --quiet "$ref"
go mod edit -replace go.viam.com/rdk="$dir"
go mod tidy
echo "rdk -> $ref ($(git -C "$dir" rev-parse --short HEAD))"
```

Run: `chmod +x mbm/ci/use-rdk.sh && mbm/ci/use-rdk.sh v1.19.0 && go build ./... && git checkout go.mod go.sum` (local build needs nlopt: `brew install nlopt` on macOS if missing)
Expected: `rdk -> v1.19.0 (...)`, a clean build, go.mod restored.

- [ ] **Step 2: Manual comparison workflow**

`.github/workflows/mbm-compare.yml`:

```yaml
name: MBM compare

on:
  workflow_dispatch:
    inputs:
      baseline_ref:
        description: rdk ref for the baseline (empty = the version pinned in go.mod)
        default: ''
      modified_ref:
        description: rdk ref to compare against the baseline
        default: main

jobs:
  compare:
    runs-on: ubuntu-latest
    timeout-minutes: 120
    steps:
      - uses: actions/checkout@v7
      - uses: actions/setup-go@v7
        with:
          go-version-file: go.mod
      # go.viam.com/rdk links against nlopt through cgo, which resolves it with pkg-config.
      - name: Install nlopt
        run: sudo apt-get update && sudo apt-get install -y pkg-config libnlopt-dev
      - name: Plan with baseline rdk
        env:
          BASELINE_REF: ${{ inputs.baseline_ref }}
        run: |
          if [ -n "$BASELINE_REF" ]; then mbm/ci/use-rdk.sh "$BASELINE_REF"; fi
          go run ./cmd-mbm run --tier=pr baseline
          git checkout go.mod go.sum
      - name: Plan with modified rdk
        env:
          MODIFIED_REF: ${{ inputs.modified_ref }}
        run: |
          mbm/ci/use-rdk.sh "$MODIFIED_REF"
          go run ./cmd-mbm run --tier=pr modified
          git checkout go.mod go.sum
      # Scoring runs on the pinned rdk so both runs are judged by the same collision checker.
      - name: Report
        run: go run ./cmd-mbm report baseline modified >> "$GITHUB_STEP_SUMMARY"
      - uses: actions/upload-artifact@v7
        if: always()
        with:
          name: mbm-compare
          path: results/mbm
```

- [ ] **Step 3: Nightly full run**

`.github/workflows/mbm-nightly.yml`:

```yaml
name: MBM nightly

on:
  schedule:
    - cron: '0 7 * * *'
  workflow_dispatch:
    inputs:
      rdk_ref:
        description: rdk ref to benchmark
        default: main

jobs:
  full:
    runs-on: ubuntu-latest
    timeout-minutes: 350
    steps:
      - uses: actions/checkout@v7
      - uses: actions/setup-go@v7
        with:
          go-version-file: go.mod
      - name: Install nlopt
        run: sudo apt-get update && sudo apt-get install -y pkg-config libnlopt-dev
      - name: Plan every family, one process each
        env:
          RDK_REF: ${{ inputs.rdk_ref || 'main' }}
        run: |
          mbm/ci/use-rdk.sh "$RDK_REF"
          go build -o mbm-bin ./cmd-mbm
          for f in table_pick table_under_pick box bookshelf_small bookshelf_tall bookshelf_thin cage; do
            ./mbm-bin run --tier=full --family="$f" nightly
          done
          git checkout go.mod go.sum
      - name: Report and OMPL logs
        if: always()
        run: |
          git checkout go.mod go.sum  # score on the pinned rdk even if planning failed midway
          go run ./cmd-mbm report nightly >> "$GITHUB_STEP_SUMMARY"
          go run ./cmd-mbm ompl-log nightly
      - uses: actions/upload-artifact@v7
        if: always()
        with:
          name: mbm-nightly
          path: results/mbm/nightly
```

GitHub-hosted runner timing is indicative only; the report header records the CPU. If the job hits its time limit, the family in progress keeps every plan written so far (records stream to disk), and the report step (`if: always()`) still runs on what exists; later families are simply missing from the table.

- [ ] **Step 4: Commit and push to the fork**

```bash
git add mbm/ci .github/workflows/mbm-compare.yml .github/workflows/mbm-nightly.yml
git commit -m "ci: MotionBenchMaker compare and nightly workflows for the fork"
git push -u origin mbm-benchmark
```

Expected: branch on `HipsterBrown/motion-testing`. `workflow_dispatch` only appears for workflows on the default branch, so trying them needs either merging the branch into the fork's `main` or running `gh workflow run mbm-compare.yml --ref mbm-benchmark -R HipsterBrown/motion-testing` (works once the workflow file exists on the default branch). **Ask the user before merging into the fork's `main` or enabling Actions on the fork.**

---

### Task 11: Local PR-tier timing and README

**Files:**
- Modify: `README.md`

- [ ] **Step 1: Time the PR tier locally**

Run: `time go run ./cmd-mbm run --tier=pr local-pr && go run ./cmd-mbm report local-pr`
Expected: 210 plans; note wall time and the table. If the PR tier takes more than about 10 minutes on a laptop, it would push rdk's workflow (which runs it twice) past its 30-minute budget: change `Tiers["pr"].Problems` to 5 and re-time.

- [ ] **Step 2: README section**

Append to `README.md`:

```markdown
## MotionBenchMaker benchmark

The `mbm` package plans the [MotionBenchMaker](https://github.com/KavrakiLab/motion_bench_maker) Panda problems (7 families, 100 problems each) with Viam's arm planner, so results line up with published MoveIt/OMPL and [VAMP](https://github.com/KavrakiLab/vamp) numbers.

```bash
go run ./cmd-mbm run --tier=pr mine             # problems 1-10 per family, 3 seeds (210 plans)
go run ./cmd-mbm run --tier=full --family=cage mine  # all 100 problems of one family, 1 seed
go run ./cmd-mbm report mine                    # per-family table
go run ./cmd-mbm report baseline mine           # comparison; exits 1 on a regression
go run ./cmd-mbm ompl-log mine                  # OMPL .log files for Planner Arena
```

Results go to `results/mbm/<name>/` (one JSON line per plan). Scoring re-checks every returned path for collisions at 0.1° joint steps; a path that fails is counted as `invalid`, never as a success. Like the planner, the re-check ignores collisions already present at a problem's start configuration (MBM starts are valid). Problems in a family run in order in one process, so armplanning's in-process roadmap is warm after the first problem.

Data: problems are MotionBenchMaker's (BSD-3, `mbm/data/problems/LICENSE`); the Panda URDF and meshes are from VAMP (Apache-2.0, `mbm/data/panda/LICENSE`), converted for rdk by `mbm/data/panda/convert.py`.
```

Record the measured PR-tier wall time from Step 1 in the PR description, not the README.

- [ ] **Step 3: Commit and push**

```bash
git add README.md mbm/run.go
git commit -m "Document the MotionBenchMaker benchmark"
git push
```
