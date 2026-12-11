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
