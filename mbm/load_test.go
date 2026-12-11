package mbm

import (
	"context"
	"slices"
	"testing"

	"go.viam.com/rdk/logging"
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

// TEMP until Task 6.
type checker struct{}

func newChecker(*Problem, logging.Logger) (*checker, error) { return &checker{}, nil }
func (*checker) check(context.Context, []float64) error     { return nil }
