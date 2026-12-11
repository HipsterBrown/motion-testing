// Package mbm runs Viam's arm planner on the MotionBenchMaker (MBM) Panda problem set and scores
// the results, so they can be compared with published MoveIt/OMPL and VAMP numbers.
package mbm

import (
	"fmt"
	"os"
	"path/filepath"
	"runtime"
	"sync"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/motionplan/armplanning"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"gopkg.in/yaml.v3"
)

// armName is the Panda's frame name in every frame system we build.
const armName = "arm"

// dataDir is this package's data folder. Resolved from the source path so the CLI works from any
// working directory; it is always built from source.
func dataDir() string {
	_, file, _, ok := runtime.Caller(0)
	if !ok {
		panic("mbm: cannot locate source directory")
	}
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

	if p.FS, err = pandaFS(); err != nil {
		return nil, err
	}
	return p, nil
}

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
