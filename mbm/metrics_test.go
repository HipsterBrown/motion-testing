package mbm

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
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

// Every Panda link geometry must support DistanceFrom against the obstacle primitive types.
func TestDistanceFromCoversPandaGeometries(t *testing.T) {
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	gifs, err := model.Geometries(make([]referenceframe.Input, len(model.DoF())))
	if err != nil {
		t.Fatal(err)
	}
	box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 1000}), r3.Vector{X: 100, Y: 100, Z: 100}, "box")
	if err != nil {
		t.Fatal(err)
	}
	cyl, err := spatialmath.NewCylinder(spatialmath.NewPoseFromPoint(r3.Vector{X: -1000}), 50, 100, "cyl")
	if err != nil {
		t.Fatal(err)
	}
	if len(gifs.Geometries()) == 0 {
		t.Fatal("no arm geometries")
	}
	for _, g := range gifs.Geometries() {
		for _, o := range []spatialmath.Geometry{box, cyl} {
			d, err := g.DistanceFrom(o)
			if err != nil {
				t.Errorf("%s vs %s: %v", g.Label(), o.Label(), err)
			} else if d < 200 || d > 1500 {
				t.Errorf("%s vs %s: distance %v mm, want roughly 1 m", g.Label(), o.Label(), d)
			}
		}
	}
}

// thinWall returns the 1 mm wall of TestRecheckCatchesThinWall shifted up by dz mm, with the
// sweep's start and goal, which rotate joint 0 from -0.6 to 0.6 rad through the base pose.
func thinWall(t *testing.T, dz float64) (wall spatialmath.Geometry, start, goal, mid []float64) {
	t.Helper()
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	mid = []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	start = append([]float64{}, mid...)
	start[0] = -0.6
	goal = append([]float64{}, mid...)
	goal[0] = 0.6
	ee, err := model.Transform(mid)
	if err != nil {
		t.Fatal(err)
	}
	// Wall at the end effector's mid-sweep position, 1 mm thin along the sweep direction
	// (tangent to the circle about the base's z-axis), 100 mm along the radius and z.
	theta := math.Atan2(ee.Point().Y, ee.Point().X)
	pt := ee.Point().Add(r3.Vector{Z: dz})
	wall, err = spatialmath.NewBox(spatialmath.NewPose(pt, &spatialmath.R4AA{Theta: theta, RZ: 1}), r3.Vector{X: 100, Y: 1, Z: 100}, "wall")
	if err != nil {
		t.Fatal(err)
	}
	return wall, start, goal, mid
}

// The sweep passes 5 mm from the wall: the path minimum must match the exact distance at the
// mid-sweep state (which the densified path samples exactly), and it is not a near miss.
func TestMinClearance(t *testing.T) {
	ctx := t.Context()
	logger := logging.NewBlankLogger("test")
	fs, err := pandaFS()
	if err != nil {
		t.Fatal(err)
	}
	newC := func(dz float64) (*checker, []float64, []float64, []float64) {
		wall, start, goal, mid := thinWall(t, dz)
		c, err := newChecker(&Problem{Start: start, Goal: goal, Obstacles: []spatialmath.Geometry{wall}, FS: fs}, logger)
		if err != nil {
			t.Fatal(err)
		}
		return c, start, goal, mid
	}
	// Colliding setup: penetration, so negative.
	c, start, goal, _ := newC(0)
	if got := c.minClearance(ctx, [][]float64{start, goal}); !(got < 0) {
		t.Errorf("colliding path clearance = %v, want negative", got)
	}
	// Bisect the wall's height until the mid-sweep state is 5 mm clear.
	lo, hi := 0.0, 1000.0
	for range 40 {
		dz := (lo + hi) / 2
		c, _, _, mid := newC(dz)
		if c.stateClearance(mid) > 5 {
			hi = dz
		} else {
			lo = dz
		}
	}
	c, start, goal, mid := newC(hi)
	ref := c.stateClearance(mid)
	if math.Abs(ref-5) > 1e-3 {
		t.Fatalf("test setup: mid-sweep clearance %v, want 5", ref)
	}
	got := c.minClearance(ctx, [][]float64{start, goal})
	// Samples are at most 0.1 degrees of joint motion apart: at most 1.8 mm of arc at 1 m reach,
	// so the true minimum is at most 0.9 mm below the nearest sample; the mid state is a sample.
	if got > 5+1e-3 || got < 5-1 {
		t.Errorf("clearance = %v, want 5 (+0, -1) mm", got)
	}
	if (Scored{Record: Record{Outcome: "ok"}, MinClearanceMm: got}).NearMiss() {
		t.Error("5 mm clearance counted as a near miss")
	}
}
