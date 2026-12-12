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
	// MinClearanceMm is the smallest distance (mm) between any arm geometry and any obstacle
	// along the densified path, computed at triangle level. A value above 0 is a true distance.
	// A value of 0 or below means touching or colliding and carries no depth: rdk returns 0 from
	// its box-contains-vertex shortcut and -1 as a sentinel for intersecting triangles.
	// NaN when the plan has no path.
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
		if s.MinClearanceMm, err = c.minClearance(ctx, r.Waypoints, runtime.GOMAXPROCS(0)); err != nil {
			return nil, fmt.Errorf("%s: clearance: %w", key, err)
		}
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
	c          *motionplan.ConstraintChecker
	fs         *referenceframe.FrameSystem
	obstacles  []spatialmath.Geometry
	obsRadius  []float64                 // bounding radius of each obstacle about its pose origin
	obsTris    [][]*spatialmath.Triangle // each obstacle's triangles in the world frame; nil if unsupported
	otriCenter [][]r3.Vector             // per obstacle triangle: bounding sphere centre and radius
	otriRadius [][]float64
	allowed    map[[2]string]bool                 // label pairs, both orders
	armRadius  map[string]float64                 // bounding radius of each arm geometry about its pose origin
	armTris    map[string][]*spatialmath.Triangle // each arm mesh's triangles in its own frame
}

// boundingRadius is the largest distance of any point of g from its pose origin, or +Inf for
// geometry types it does not know (which disables pruning for them). It is the same in every
// pose, so it is computed once. Obstacles are boxes and cylinders (see primitive) and the arm
// geometries are URDF collision meshes; nothing else is bounded.
func boundingRadius(g spatialmath.Geometry) float64 {
	switch m := g.(type) {
	case *spatialmath.Cylinder:
		return boundingRadius(m.ToMesh())
	case *spatialmath.Mesh:
		var r float64
		for _, t := range m.Triangles() { // mesh triangles are in the mesh's own frame
			for _, p := range t.Points() {
				r = math.Max(r, p.Norm())
			}
		}
		return r
	}
	if d := g.ToProtobuf().GetBox().GetDimsMm(); d != nil { // a box: half its diagonal
		return 0.5 * r3.Vector{X: d.X, Y: d.Y, Z: d.Z}.Norm()
	}
	return math.Inf(1)
}

// worldTriangles returns an obstacle as triangles in the world frame: the 12 triangles of a box,
// or a cylinder's tessellation. It returns nil for any other geometry.
func worldTriangles(o spatialmath.Geometry) []*spatialmath.Triangle {
	pose := o.Pose()
	var tris []*spatialmath.Triangle
	add := func(a, b, c r3.Vector) {
		w := func(p r3.Vector) r3.Vector { return spatialmath.TransformPointByPose(pose, p) }
		tris = append(tris, spatialmath.NewTriangle(w(a), w(b), w(c)))
	}
	if cyl, ok := o.(*spatialmath.Cylinder); ok {
		for _, t := range cyl.ToMesh().Triangles() { // local triangles; the mesh's pose is the cylinder's
			pts := t.Points()
			add(pts[0], pts[1], pts[2])
		}
		return tris
	}
	d := o.ToProtobuf().GetBox().GetDimsMm()
	if d == nil {
		return nil
	}
	h := [3]float64{d.X / 2, d.Y / 2, d.Z / 2}
	// Each of the 6 faces is a quad over corners (+-u, +-v) at +-h on the third axis.
	for axis := range 3 {
		u, v := (axis+1)%3, (axis+2)%3
		for _, sign := range []float64{-1, 1} {
			corner := func(su, sv float64) r3.Vector {
				var c [3]float64
				c[axis], c[u], c[v] = sign*h[axis], su*h[u], sv*h[v]
				return r3.Vector{X: c[0], Y: c[1], Z: c[2]}
			}
			add(corner(-1, -1), corner(1, -1), corner(1, 1))
			add(corner(-1, -1), corner(1, 1), corner(-1, 1))
		}
	}
	return tris
}

// addObstacle records o with its bounding radius and world-frame triangles for exact distances.
func (c *checker) addObstacle(o spatialmath.Geometry) {
	c.obstacles = append(c.obstacles, o)
	c.obsRadius = append(c.obsRadius, boundingRadius(o))
	tris := worldTriangles(o)
	c.obsTris = append(c.obsTris, tris)
	var centers []r3.Vector
	var radii []float64
	for _, t := range tris {
		pts := t.Points()
		center := pts[0].Add(pts[1]).Add(pts[2]).Mul(1.0 / 3)
		centers = append(centers, center)
		radii = append(radii, max(pts[0].Sub(center).Norm(), pts[1].Sub(center).Norm(), pts[2].Sub(center).Norm()))
	}
	c.otriCenter = append(c.otriCenter, centers)
	c.otriRadius = append(c.otriRadius, radii)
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
	ck := &checker{
		c: c, fs: p.FS, allowed: allowed,
		armRadius: map[string]float64{}, armTris: map[string][]*spatialmath.Triangle{},
	}
	for _, o := range p.Obstacles {
		ck.addObstacle(o)
	}
	for _, gif := range geoms {
		for _, g := range gif.Geometries() {
			ck.armRadius[g.Label()] = boundingRadius(g)
			if m, ok := g.(*spatialmath.Mesh); ok {
				ck.armTris[g.Label()] = m.Triangles()
			}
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

// clearanceBelow is min(bound, the smallest distance (mm) between an arm geometry and an obstacle
// at configuration q), skipping pairs the problem allows to collide; see Scored.MinClearanceMm
// for the meaning of values at or below 0. It does not use the constraint checker, whose
// distance is only a lower bound. Both pruning steps only skip pairs whose
// distance is provably at least best, so the result does not depend on bound or on pair order.
//
// rdk's Mesh.DistanceFrom is exact only when the two meshes' world bounding boxes overlap; for
// separated bounding-box nodes it returns the box gap, a lower bound (spatialmath/bvh.go,
// bvhDistanceFromBVH). A positive result below best is therefore refined to the exact distance
// over the mesh's triangles.
func (c *checker) clearanceBelow(q []float64, bound float64) (float64, error) {
	best := bound
	geoms, err := referenceframe.FrameSystemGeometries(c.fs, referenceframe.FrameSystemInputs{armName: q})
	if err != nil {
		return math.NaN(), err
	}
	for _, gif := range geoms {
		for _, g := range gif.Geometries() {
			ar, ok := c.armRadius[g.Label()]
			if !ok {
				ar = math.Inf(1)
			}
			for i, o := range c.obstacles {
				if lb := g.Pose().Point().Sub(o.Pose().Point()).Norm() - ar - c.obsRadius[i]; lb > 0 && lb >= best {
					continue
				}
				if c.allowed[[2]string{g.Label(), o.Label()}] {
					continue
				}
				d, err := g.DistanceFrom(o)
				if err != nil {
					return math.NaN(), fmt.Errorf("%s vs %s: %w", g.Label(), o.Label(), err)
				}
				if d > 0 && d < best {
					d = c.exactDistance(g, i, best)
				}
				best = math.Min(best, d)
			}
		}
	}
	return best, nil
}

// exactDistance is the exact distance between arm mesh g and obstacle i, or a value of at least
// bound when it cannot be below bound. It is the minimum over triangle pairs of
// Triangle.DistanceFrom(Triangle), which rdk computes exactly (-1 for intersecting triangles).
// Falls back to rdk's Mesh.DistanceFrom for geometry it has no triangles for.
func (c *checker) exactDistance(g spatialmath.Geometry, i int, bound float64) float64 {
	local, otris := c.armTris[g.Label()], c.obsTris[i]
	if local == nil || otris == nil {
		d, _ := g.DistanceFrom(c.obstacles[i]) // already succeeded in the caller
		return d
	}
	pose, oc := g.Pose(), c.obstacles[i].Pose().Point()
	best := bound
	for _, lt := range local {
		pts := lt.Points()
		w := [3]r3.Vector{
			spatialmath.TransformPointByPose(pose, pts[0]),
			spatialmath.TransformPointByPose(pose, pts[1]),
			spatialmath.TransformPointByPose(pose, pts[2]),
		}
		tr := math.Max(w[1].Sub(w[0]).Norm(), w[2].Sub(w[0]).Norm())
		if lb := w[0].Sub(oc).Norm() - tr - c.obsRadius[i]; lb > 0 && lb >= best {
			continue
		}
		wt := spatialmath.NewTriangle(w[0], w[1], w[2])
		for k, ot := range otris {
			// Triangle-triangle distance is costly; skip pairs whose bounding spheres are apart.
			if lb := w[0].Sub(c.otriCenter[i][k]).Norm() - tr - c.otriRadius[i][k]; lb > 0 && lb >= best {
				continue
			}
			d, err := wt.DistanceFrom(ot)
			if err != nil {
				continue // triangle-triangle distance does not fail
			}
			best = math.Min(best, d)
		}
	}
	return best
}

// minClearance is the minimum clearanceBelow over the densified path, NaN for an empty path.
// States are independent, so they are split across workers; the result does not depend on the
// worker count. It returns an error if any state cannot be measured or ctx is cancelled.
func (c *checker) minClearance(ctx context.Context, path [][]float64, workers int) (float64, error) {
	dense := densify(path)
	if len(dense) == 0 {
		return math.NaN(), nil
	}
	workers = min(max(1, workers), len(dense))
	bests := make([]float64, workers)
	errs := make([]error, workers)
	var wg sync.WaitGroup
	for w := range workers {
		bests[w] = math.Inf(1)
		wg.Add(1)
		go func() {
			defer wg.Done()
			for k := w; k < len(dense); k += workers {
				if errs[w] = ctx.Err(); errs[w] != nil {
					return
				}
				if bests[w], errs[w] = c.clearanceBelow(dense[k], bests[w]); errs[w] != nil {
					return
				}
			}
		}()
	}
	wg.Wait()
	best := math.Inf(1)
	for w := range workers {
		if errs[w] != nil {
			return math.NaN(), errs[w]
		}
		best = math.Min(best, bests[w])
	}
	return best, nil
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
