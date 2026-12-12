package mbm

import (
	"context"
	"fmt"
	"math"
	"runtime"
	"sync"

	"github.com/golang/geo/r3"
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
	// MinClearanceMm is the smallest distance (mm, negative = penetration) between any arm
	// geometry and any obstacle along the densified path. NaN when the plan has no path.
	MinClearanceMm float64
}

// NearMissMm is the clearance below which an ok plan counts as a near miss.
const NearMissMm = 1.0

// NearMiss reports whether the plan is ok but its path comes closer than NearMissMm to an obstacle.
func (s Scored) NearMiss() bool { return s.Outcome == "ok" && s.MinClearanceMm < NearMissMm }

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
		s := Scored{Record: r, MinClearanceMm: math.NaN()}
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
		s.MinClearanceMm = c.minClearance(ctx, r.Waypoints)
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
	c         *motionplan.ConstraintChecker
	fs        *referenceframe.FrameSystem
	obstacles []spatialmath.Geometry
	obsRadius []float64          // bounding radius of each obstacle about its pose origin
	allowed   map[[2]string]bool // label pairs, both orders
	armRadius map[string]float64 // bounding radius of each arm geometry about its pose origin
}

// boxSampleMm is the surface sampling used to bound a box.
const boxSampleMm = 5

// boundingRadius is the largest distance of any vertex of g from its pose origin, or +Inf for
// geometry types it cannot bound. It is the same in every pose, so it is computed once.
func boundingRadius(g spatialmath.Geometry) float64 {
	var pts []r3.Vector
	switch m := g.(type) {
	case *spatialmath.Cylinder:
		return boundingRadius(m.ToMesh())
	case *spatialmath.Mesh:
		for _, t := range m.Triangles() { // mesh triangles are in the mesh's own frame
			pts = append(pts, t.Points()...)
		}
	default:
		// A box: its surface samples at boxSampleMm reach every face to within that spacing.
		origin := g.Pose().Point()
		var r float64
		for _, p := range g.ToPoints(boxSampleMm) {
			r = math.Max(r, p.Sub(origin).Norm())
		}
		return r + math.Sqrt(3)*boxSampleMm
	}
	var r float64
	for _, p := range pts {
		r = math.Max(r, p.Norm())
	}
	return r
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
	allowed := map[[2]string]bool{}
	for _, a := range p.Allowed {
		allowed[[2]string{a.Frame1, a.Frame2}] = true
		allowed[[2]string{a.Frame2, a.Frame1}] = true
	}
	ck := &checker{c: c, fs: p.FS, obstacles: p.Obstacles, allowed: allowed, armRadius: map[string]float64{}}
	for _, o := range p.Obstacles {
		ck.obsRadius = append(ck.obsRadius, boundingRadius(o))
	}
	for _, gif := range geoms {
		for _, g := range gif.Geometries() {
			ck.armRadius[g.Label()] = boundingRadius(g)
		}
	}
	return ck, nil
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

// stateClearance is the smallest exact distance (mm, negative = penetration) between an arm
// geometry and an obstacle at configuration q, skipping pairs the problem allows to collide.
// It does not use the constraint checker, whose distance is only a lower bound.
func (c *checker) stateClearance(q []float64) float64 { return c.clearanceBelow(q, math.Inf(1)) }

// clearanceBelow is min(stateClearance(q), bound). Pairs whose bounding spheres are already
// farther apart than bound cannot lower the result and skip the exact mesh distance.
func (c *checker) clearanceBelow(q []float64, bound float64) float64 {
	best := bound
	geoms, err := referenceframe.FrameSystemGeometries(c.fs, referenceframe.FrameSystemInputs{armName: q})
	if err != nil {
		return math.NaN()
	}
	for _, gif := range geoms {
		for _, g := range gif.Geometries() {
			for i, o := range c.obstacles {
				if g.Pose().Point().Sub(o.Pose().Point()).Norm()-c.armRadius[g.Label()]-c.obsRadius[i] >= best {
					continue
				}
				if c.allowed[[2]string{g.Label(), o.Label()}] {
					continue
				}
				d, err := g.DistanceFrom(o)
				if err != nil {
					return math.NaN()
				}
				best = math.Min(best, d)
			}
		}
	}
	return best
}

// minClearance is the minimum stateClearance over the densified path; NaN if any state fails.
// States are independent, so they are split across workers, each pruning against its own best.
func (c *checker) minClearance(ctx context.Context, path [][]float64) float64 {
	dense := densify(path)
	workers := min(runtime.GOMAXPROCS(0), max(1, len(dense)))
	bests := make([]float64, workers)
	var wg sync.WaitGroup
	for w := range workers {
		bests[w] = math.Inf(1)
		wg.Add(1)
		go func() {
			defer wg.Done()
			for k := w; k < len(dense); k += workers {
				if ctx.Err() != nil {
					bests[w] = math.NaN()
					return
				}
				d := c.clearanceBelow(dense[k], bests[w])
				bests[w] = d
				if math.IsNaN(d) {
					return
				}
			}
		}()
	}
	wg.Wait()
	best := math.Inf(1)
	for _, b := range bests {
		if math.IsNaN(b) {
			return b
		}
		best = math.Min(best, b)
	}
	return best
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
