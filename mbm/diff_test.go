package mbm

import (
	"math"
	"strings"
	"testing"
)

func sc(family string, problem, seed int, outcome string, timeS, joint float64) Scored {
	r := Record{Family: family, Problem: problem, Seed: seed, Outcome: outcome, TimeS: timeS}
	return Scored{Record: r, JointLength: joint, MinClearanceMm: math.NaN()}
}

func labels(r DiffResult) map[int]string {
	m := map[int]string{}
	for _, p := range r.Pairs {
		m[p.Problem] = p.Label
	}
	return m
}

func TestDiffLabelsAndCounts(t *testing.T) {
	base := []Scored{
		sc("cage", 1, 1, "error", 1, 0), sc("cage", 2, 1, "ok", 1, 1),
		sc("cage", 3, 1, "invalid", 1, 1), sc("cage", 4, 1, "ok", 1, 1),
		sc("cage", 9, 1, "ok", 1, 1), // only in base
	}
	cand := []Scored{
		sc("cage", 1, 1, "ok", 1, 1), sc("cage", 2, 1, "timeout", 1, 0),
		sc("cage", 3, 1, "error", 1, 0), sc("cage", 4, 1, "ok", 1, 1),
		sc("cage", 8, 1, "ok", 1, 1), // only in cand
	}
	r := Diff(base, cand, nil)
	want := map[int]string{1: "fixed", 2: "new failure", 3: "still failing", 4: "same"}
	for k, v := range want {
		if got := labels(r)[k]; got != v {
			t.Errorf("problem %d: got %q want %q", k, got, v)
		}
	}
	if len(r.Pairs) != 4 || r.OnlyBase != 1 || r.OnlyCand != 1 {
		t.Errorf("pairs=%d onlyBase=%d onlyCand=%d", len(r.Pairs), r.OnlyBase, r.OnlyCand)
	}
	if r.Fixed != 1 || r.NewFailures != 1 || r.StillFailing != 1 || !r.Regressed() {
		t.Errorf("counts %+v", r)
	}
	if r2 := Diff(base[:1], cand[:1], nil); r2.Regressed() {
		t.Error("no new failures should not regress")
	}
}

func TestDiffUnstable(t *testing.T) {
	base := []Scored{sc("cage", 1, 1, "error", 1, 0), sc("cage", 2, 1, "ok", 1, 1)}
	cand := []Scored{sc("cage", 1, 1, "ok", 1, 1), sc("cage", 2, 1, "error", 1, 0)}
	r := Diff(base, cand, []SetEntry{{"cage", 1, 1}, {"cage", 2, 1}})
	if r.Fixed != 0 || r.NewFailures != 0 || r.Unstable != 2 || r.Regressed() {
		t.Errorf("counts %+v", r)
	}
	out := r.Format(false)
	if !strings.Contains(out, "fixed (unstable)") || !strings.Contains(out, "new failure (unstable)") {
		t.Errorf("unstable lines missing:\n%s", out)
	}
	if !strings.Contains(out, "SUMMARY fixed=0 new_failures=0 still_failing=0 unstable=2 ") {
		t.Errorf("summary:\n%s", out)
	}
}

// Unstable counts only suppressed flips; an unstable pair that did not flip is not counted.
func TestDiffUnstableCountsOnlySuppressedFlips(t *testing.T) {
	base := []Scored{sc("cage", 1, 1, "ok", 1, 1), sc("cage", 2, 1, "error", 1, 0), sc("cage", 3, 1, "ok", 1, 1)}
	cand := []Scored{sc("cage", 1, 1, "ok", 1, 1), sc("cage", 2, 1, "error", 1, 0), sc("cage", 3, 1, "error", 1, 0)}
	r := Diff(base, cand, []SetEntry{{"cage", 1, 1}, {"cage", 2, 1}, {"cage", 3, 1}})
	if r.Unstable != 1 || r.StillFailing != 1 {
		t.Errorf("unstable=%d still_failing=%d, want 1 and 1", r.Unstable, r.StillFailing)
	}
}

func clr(s Scored, mm float64) Scored {
	s.MinClearanceMm = mm
	return s
}

func TestDiffNearMissesAndClearance(t *testing.T) {
	base := []Scored{
		clr(sc("cage", 1, 1, "ok", 1, 1), 5), clr(sc("cage", 2, 1, "ok", 1, 1), 5),
		clr(sc("cage", 3, 1, "ok", 1, 1), 5), clr(sc("cage", 4, 1, "ok", 1, 1), 5),
		sc("cage", 5, 1, "error", 1, 0),
	}
	cand := []Scored{
		clr(sc("cage", 1, 1, "ok", 1, 1), 0.5),       // near miss
		clr(sc("cage", 2, 1, "ok", 1, 1), 3),         // fine
		clr(sc("cage", 3, 1, "ok", 1, 1), 0.2),       // near miss but unstable: not counted
		clr(sc("cage", 4, 1, "invalid", 1, 1), -0.3), // not ok: not a near miss
		clr(sc("cage", 5, 1, "ok", 1, 1), 0.1),       // base has no path: near miss, no clearance pair
	}
	r := Diff(base, cand, []SetEntry{{"cage", 3, 1}})
	if r.NearMisses != 2 {
		t.Errorf("near misses = %d, want 2", r.NearMisses)
	}
	out := r.Format(true)
	if !strings.Contains(out, "clearance 5.00 → 0.50 mm") || !strings.Contains(out, "clearance 5.00 → -0.30 mm") {
		t.Errorf("clearance missing:\n%s", out)
	}
	if strings.Contains(out, "cage 5 seed 1: error → ok, fixed, clearance") {
		t.Errorf("clearance printed without a base path:\n%s", out)
	}
	if !strings.HasSuffix(strings.TrimSpace(out), "near_misses=2") {
		t.Errorf("summary:\n%s", out)
	}
}

func TestDiffMaxRowHasNoPairCount(t *testing.T) {
	base := []Scored{sc("cage", 1, 1, "ok", 1, 1), sc("cage", 2, 1, "ok", 1, 1), sc("box", 1, 1, "ok", 1, 1)}
	out := Diff(base, base, nil).Format(false)
	if !strings.Contains(out, "| max | - |") {
		t.Errorf("max row should print - for the pair count:\n%s", out)
	}
}

func TestDiffStats(t *testing.T) {
	var base, cand []Scored
	// Time ratios 1..4 and path ratios 2,2,2,4; a pair with both times under 50 ms is skipped for time only.
	for i, ratio := range []float64{1, 2, 3, 4} {
		base = append(base, sc("cage", i+1, 1, "ok", 1, 1))
		path := 2.0
		if i == 3 {
			path = 4
		}
		cand = append(cand, sc("cage", i+1, 1, "ok", ratio, path))
	}
	base = append(base, sc("cage", 5, 1, "ok", 0.01, 1))
	cand = append(cand, sc("cage", 5, 1, "ok", 0.04, 1)) // ratio 4 skipped; path 1
	base = append(base, sc("box", 1, 1, "ok", 0.01, 1))
	cand = append(cand, sc("box", 1, 1, "ok", 0.02, 3)) // no time data, path 3
	r := Diff(base, cand, nil)
	f := map[string]FamilyDiff{}
	for _, d := range r.Families {
		f[d.Family] = d
	}
	c := f["cage"]
	if c.N != 5 || c.TimeMedian != 2.5 || c.TimeP95 != 3.5 || c.PathMedian != 2 {
		t.Errorf("cage %+v", c)
	}
	if b := f["box"]; b.N != 1 || !math.IsNaN(b.TimeMedian) || b.PathMedian != 3 {
		t.Errorf("box %+v", b)
	}
	if r.MaxTimeMedian != 2.5 || r.MaxTimeP95 != 3.5 || r.MaxPathMedian != 3 {
		t.Errorf("max %+v", r)
	}
	if !strings.Contains(r.Format(false), "max_time_median=2.500 max_time_p95=3.500 max_path_median=3.000") {
		t.Errorf("summary:\n%s", r.Format(false))
	}
	if !strings.Contains(Diff(nil, nil, nil).Format(false), "max_time_median=nan max_time_p95=nan max_path_median=nan") {
		t.Error("empty should be nan")
	}
}

func TestPairRecords(t *testing.T) {
	r := func(f string, p, s int) Record { return Record{Family: f, Problem: p, Seed: s} }
	base := []Record{r("a", 1, 1), r("a", 2, 1), r("b", 1, 1), r("b", 1, 2)}
	cand := []Record{r("b", 1, 2), r("a", 1, 1), r("c", 9, 1)}
	b, c, onlyBase, onlyCand := PairRecords(base, cand)
	if len(b) != 2 || b[0].Seed != 1 || b[0].Family != "a" || b[1].Family != "b" || b[1].Seed != 2 {
		t.Errorf("base = %v", b)
	}
	if len(c) != 2 || c[0].Family != "b" || c[1].Family != "a" {
		t.Errorf("cand = %v", c)
	}
	if onlyBase != 2 || onlyCand != 1 {
		t.Errorf("only = %d, %d", onlyBase, onlyCand)
	}
}
