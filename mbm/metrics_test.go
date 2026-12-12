package mbm

import (
	"context"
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

// thinWall returns the 1 mm wall of TestRecheckCatchesThinWall, with the sweep's start and goal,
// which rotate joint 0 from -0.6 to 0.6 rad through the mid pose.
func thinWall(t *testing.T) (wall spatialmath.Geometry, start, goal []float64) {
	t.Helper()
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	mid := []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	start = append([]float64{}, mid...)
	start[0] = -0.6
	goal = append([]float64{}, mid...)
	goal[0] = 0.6
	ee, err := model.Transform(mid)
	if err != nil {
		t.Fatal(err)
	}
	theta := math.Atan2(ee.Point().Y, ee.Point().X)
	pose := spatialmath.NewPose(ee.Point(), &spatialmath.R4AA{Theta: theta, RZ: 1})
	wall, err = spatialmath.NewBox(pose, r3.Vector{X: 100, Y: 1, Z: 100}, "wall")
	if err != nil {
		t.Fatal(err)
	}
	return wall, start, goal
}

func newTestChecker(t *testing.T, start, goal []float64, obstacles ...spatialmath.Geometry) *checker {
	t.Helper()
	fs, err := pandaFS()
	if err != nil {
		t.Fatal(err)
	}
	c, err := newChecker(&Problem{Start: start, Goal: goal, Obstacles: obstacles, FS: fs}, logging.NewBlankLogger("test"))
	if err != nil {
		t.Fatal(err)
	}
	return c
}

// The sweep through the wall gives a clearance at or below zero (the value is a sentinel, not a depth).
func TestMinClearanceCollidingIsNotPositive(t *testing.T) {
	wall, start, goal := thinWall(t)
	c := newTestChecker(t, start, goal, wall)
	got, err := c.minClearance(t.Context(), [][]float64{start, goal}, 4)
	if err != nil || !(got <= 0) {
		t.Errorf("colliding path clearance = %v, %v; want <= 0", got, err)
	}
}

// wallBeside returns a large thin wall whose face is offsetMm from the nearest point of the arm's
// links at q, with the face normal n horizontal at angle theta. The arm lies on the +n side, the
// closest arm point to a plane is a mesh vertex, and the wall is far larger than the arm, so the
// exact clearance is min over vertices of (n.v - face), with no reference to the code under test.
func wallBeside(t *testing.T, q []float64, theta, offsetMm float64) (spatialmath.Geometry, float64) {
	t.Helper()
	fs, err := pandaFS()
	if err != nil {
		t.Fatal(err)
	}
	geoms, err := referenceframe.FrameSystemGeometries(fs, referenceframe.FrameSystemInputs{armName: q})
	if err != nil {
		t.Fatal(err)
	}
	n := r3.Vector{X: math.Cos(theta), Y: math.Sin(theta)}
	minProj := math.Inf(1)
	for _, gif := range geoms {
		for _, g := range gif.Geometries() {
			m := g.(*spatialmath.Mesh)
			for _, tri := range m.Triangles() {
				for _, p := range tri.Points() {
					minProj = math.Min(minProj, n.Dot(spatialmath.TransformPointByPose(m.Pose(), p)))
				}
			}
		}
	}
	face := minProj - offsetMm // the wall's near face
	center := n.Mul(face - 0.5)
	pose := spatialmath.NewPose(center, &spatialmath.R4AA{Theta: theta, RZ: 1})
	wall, err := spatialmath.NewBox(pose, r3.Vector{X: 1, Y: 6000, Z: 6000}, "wall")
	if err != nil {
		t.Fatal(err)
	}
	return wall, offsetMm
}

// Known geometry: the arm is exactly 5 mm (and 2 mm) from a large wall, axis-aligned and rotated.
// Close range exercises the triangle-level refinement, not only the bounding-box path.
func TestMinClearanceKnownOffset(t *testing.T) {
	q := []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	for _, theta := range []float64{0, 0.5, 2.0} {
		for _, off := range []float64{5, 2} {
			wall, want := wallBeside(t, q, theta, off)
			c := newTestChecker(t, q, q, wall)
			// A path of two identical states is one sample, so the minimum is exact.
			got, err := c.minClearance(t.Context(), [][]float64{q, q}, 1)
			if err != nil {
				t.Fatal(err)
			}
			if math.Abs(got-want) > 1e-6 {
				t.Errorf("theta %v: clearance = %v, want %v", theta, got, want)
			}
			if (Scored{Record: Record{Outcome: "ok"}, MinClearanceMm: got}).NearMiss() != (want < NearMissMm) {
				t.Errorf("theta %v offset %v: wrong near-miss verdict", theta, want)
			}
		}
	}
}

// rdk's Mesh.DistanceFrom returns a bounding-box gap (6.57 here) where the true distance is
// 31.57; the refinement must return the true value for a rotated box and for a cylinder.
func TestExactDistanceBeatsBoundingBoxLowerBound(t *testing.T) {
	rot := spatialmath.NewPose(r3.Vector{}, &spatialmath.R4AA{Theta: math.Pi / 4, RZ: 1})
	box, err := spatialmath.NewBox(rot, r3.Vector{X: 50, Y: 50, Z: 50}, "box")
	if err != nil {
		t.Fatal(err)
	}
	cyl, err := spatialmath.NewCylinder(rot, 25, 50, "cyl")
	if err != nil {
		t.Fatal(err)
	}
	tri := spatialmath.NewTriangle(r3.Vector{X: 40, Y: 40}, r3.Vector{X: 40.5, Y: 40.5}, r3.Vector{X: 40, Y: 40, Z: 0.5})
	mesh := spatialmath.NewMesh(spatialmath.NewZeroPose(), []*spatialmath.Triangle{tri}, "m")
	for _, tc := range []struct {
		o        spatialmath.Geometry
		lo, hi   float64
		wantName string
	}{
		{box, 31.5685 - 1e-3, 31.5685 + 1e-3, "box"},
		{cyl, 31.5, 32.3, "cylinder"}, // a 16-sided polygon: at most a few percent beyond the circle
	} {
		if lb, _ := mesh.DistanceFrom(tc.o); lb > 10 {
			t.Fatalf("%s: rdk lower bound %v; the test no longer shows the bounding-box gap", tc.wantName, lb)
		}
		c := &checker{armTris: map[string][]*spatialmath.Triangle{"m": mesh.Triangles()}}
		c.addObstacle(tc.o)
		if got := c.exactDistance(mesh, 0, math.Inf(1)); got < tc.lo || got > tc.hi {
			t.Errorf("%s: exact distance = %v, want in [%v, %v]", tc.wantName, got, tc.lo, tc.hi)
		}
	}
}

// The reported clearance must not depend on how states are split across workers.
func TestMinClearanceIndependentOfWorkers(t *testing.T) {
	wall, start, _ := thinWall(t)
	q := []float64{0, -0.785, 0, -2.356, 0, 1.571, 0.785}
	q2 := append([]float64{}, q...)
	q2[0], q2[3] = 0.04, -2.3
	far, _ := wallBeside(t, q, 0.5, 3)
	canPose := spatialmath.NewPose(r3.Vector{X: 400, Y: -300, Z: 300}, &spatialmath.R4AA{Theta: 0.3, RX: 1})
	cyl, err := spatialmath.NewCylinder(canPose, 60, 200, "can")
	if err != nil {
		t.Fatal(err)
	}
	// Three obstacles, one 3 mm from the arm at q.
	c := newTestChecker(t, start, start, far, cyl, wall)
	path := [][]float64{q, q2}
	var first float64
	for i, workers := range []int{1, 4, 3, 7} {
		got, err := c.minClearance(t.Context(), path, workers)
		if err != nil {
			t.Fatal(err)
		}
		if i == 0 {
			first = got
		} else if math.Float64bits(got) != math.Float64bits(first) {
			t.Errorf("%d workers: %v, 1 worker: %v", workers, got, first)
		}
	}
}

func TestMinClearanceEmptyPathAndCancel(t *testing.T) {
	wall, start, goal := thinWall(t)
	c := newTestChecker(t, start, goal, wall)
	if got, err := c.minClearance(t.Context(), nil, 2); err != nil || !math.IsNaN(got) {
		t.Errorf("empty path: %v, %v; want NaN, nil", got, err)
	}
	ctx, cancel := context.WithCancel(t.Context())
	cancel()
	if _, err := c.minClearance(ctx, [][]float64{start, goal}, 2); err == nil {
		t.Error("cancelled context should be an error")
	}
}
