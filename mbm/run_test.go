package mbm

import (
	"errors"
	"os"
	"path/filepath"
	"reflect"
	"strings"
	"testing"
)

func TestClassify(t *testing.T) {
	cases := []struct {
		err  error
		took float64
		want string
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

func TestRunKeepsExistingMeta(t *testing.T) {
	dir := t.TempDir()
	if err := writeMeta(dir, Meta{Tier: "t", Started: "first"}); err != nil {
		t.Fatal(err)
	}
	if err := Run(t.Context(), Tier{Name: "t"}, dir, nil, nil); err != nil {
		t.Fatal(err)
	}
	b, err := os.ReadFile(filepath.Join(dir, "meta.json"))
	if err != nil || !strings.Contains(string(b), `"first"`) {
		t.Fatalf("meta overwritten: %s, %v", b, err)
	}
}
