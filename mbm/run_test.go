package mbm

import (
	"errors"
	"os"
	"path/filepath"
	"reflect"
	"strings"
	"testing"
	"time"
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

func TestReadSet(t *testing.T) {
	path := filepath.Join(t.TempDir(), "x.set")
	body := "# header\n\ncage 90 # trailing\ntable_pick 1 7\n  bookshelf_tall   79  2  \n"
	if err := os.WriteFile(path, []byte(body), 0o600); err != nil {
		t.Fatal(err)
	}
	got, err := ReadSet(path)
	if err != nil {
		t.Fatal(err)
	}
	want := []SetEntry{{"cage", 90, 1}, {"table_pick", 1, 7}, {"bookshelf_tall", 79, 2}}
	if !reflect.DeepEqual(got, want) {
		t.Fatalf("got %+v, want %+v", got, want)
	}
	for _, bad := range []string{"cage 1\nnope 2\n", "cage x\n", "cage 101\n", "cage 0\n", "cage\n", "cage 1 s\n", "cage 1 0\n"} {
		if err := os.WriteFile(path, []byte(bad), 0o600); err != nil {
			t.Fatal(err)
		}
		if _, err := ReadSet(path); err == nil || !strings.Contains(err.Error(), "line ") {
			t.Errorf("%q: err = %v, want line number", bad, err)
		}
	}
	if err := os.WriteFile(path, []byte("cage 1\nnope 2\n"), 0o600); err != nil {
		t.Fatal(err)
	}
	if _, err := ReadSet(path); err == nil || !strings.Contains(err.Error(), "line 2") {
		t.Errorf("err = %v, want line 2", err)
	}
}

func TestRunSet(t *testing.T) {
	if testing.Short() {
		t.Skip("plans real problems")
	}
	dir := t.TempDir()
	entries := []SetEntry{{"table_pick", 1, 1}, {"table_pick", 2, 3}}
	if err := RunSet(t.Context(), "set:test.set", entries, dir, nil); err != nil {
		t.Fatal(err)
	}
	recs, meta, err := ReadResults(dir)
	if err != nil {
		t.Fatal(err)
	}
	if len(recs) != 2 || recs[0].Problem != 1 || recs[1].Problem != 2 || recs[1].Seed != 3 || meta.Tier != "set:test.set" {
		t.Fatalf("got %+v %+v", recs, meta)
	}
}

func TestRunSetRefusesExistingResults(t *testing.T) {
	for _, file := range []string{"meta.json", "cage.jsonl"} {
		dir := t.TempDir()
		if err := os.WriteFile(filepath.Join(dir, file), nil, 0o600); err != nil {
			t.Fatal(err)
		}
		err := RunSet(t.Context(), "set:x", []SetEntry{{"table_pick", 1, 1}}, dir, nil)
		if err == nil || !strings.Contains(err.Error(), "pick a new name") {
			t.Errorf("%s: err = %v", file, err)
		}
	}
}

func TestPlanJobRecord(t *testing.T) {
	if testing.Short() {
		t.Skip("plans a real problem")
	}
	rec, err := PlanJob(t.Context(), SetEntry{"table_pick", 1, 1}, nil)
	if err != nil {
		t.Fatal(err)
	}
	if rec.Family != "table_pick" || rec.Problem != 1 || rec.Seed != 1 || rec.Outcome != "ok" || len(rec.Waypoints) < 2 {
		t.Fatalf("got %+v", rec)
	}
}

func TestIsolatedFailingChildContinues(t *testing.T) {
	exe := filepath.Join(t.TempDir(), "child.sh")
	script := "#!/bin/sh\necho oops >&2\nif [ \"$5\" = 2 ]; then echo 'not json'; exit 0; fi\nexit 3\n"
	if err := os.WriteFile(exe, []byte(script), 0o700); err != nil {
		t.Fatal(err)
	}
	dir := t.TempDir()
	entries := []SetEntry{{"table_pick", 1, 1}, {"table_pick", 2, 2}, {"cage", 3, 1}}
	if err := RunSetIsolated(t.Context(), exe, "set:x", entries, dir, nil); err != nil {
		t.Fatal(err)
	}
	recs, meta, err := ReadResults(dir)
	if err != nil {
		t.Fatal(err)
	}
	if meta.Tier != "set:x+isolated" {
		t.Errorf("tier %q", meta.Tier)
	}
	if len(recs) != 3 {
		t.Fatalf("got %+v", recs)
	}
	for _, r := range recs {
		if r.Outcome != "error" || !strings.Contains(r.Error, "oops") || (r.Problem == 2 && !strings.Contains(r.Error, "unparsable")) {
			t.Errorf("got %+v", r)
		}
	}
	if recs[0].Problem != 1 || recs[1].Problem != 2 || recs[2].Family != "cage" { // Families order, then job order
		t.Errorf("order: %+v", recs)
	}
}

func TestIsolatedChildDeadlineAndChecks(t *testing.T) {
	old := childDeadline
	childDeadline = 300 * time.Millisecond
	t.Cleanup(func() { childDeadline = old })
	dir := t.TempDir()
	hang := filepath.Join(dir, "hang.sh")
	wrong := filepath.Join(dir, "wrong.sh")
	panicky := filepath.Join(dir, "panic.sh")
	for p, body := range map[string]string{
		hang:    "sleep 1000\n",
		wrong:   `echo '{"family":"cage","problem":9,"seed":1,"outcome":"ok","time_s":3}'` + "\n",
		panicky: "echo 'panic: boom' >&2\necho 'goroutine 1' >&2\nexit 2\n",
	} {
		if err := os.WriteFile(p, []byte("#!/bin/sh\n"+body), 0o700); err != nil {
			t.Fatal(err)
		}
	}
	j := SetEntry{"table_pick", 1, 1}
	start := time.Now()
	r := runChild(t.Context(), hang, j, false)
	if r.Outcome != "error" || !strings.Contains(r.Error, "timed out") || r.TimeS != 0 || time.Since(start) > 20*time.Second {
		t.Errorf("hang: %+v after %v", r, time.Since(start))
	}
	if r := runChild(t.Context(), wrong, j, false); r.Outcome != "error" || !strings.Contains(r.Error, "not this job") || r.TimeS != 0 {
		t.Errorf("wrong: %+v", r)
	}
	if r := runChild(t.Context(), panicky, j, false); !strings.Contains(r.Error, "first panic: boom") {
		t.Errorf("panic: %+v", r)
	}
}
