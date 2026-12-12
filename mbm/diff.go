package mbm

import (
	"fmt"
	"math"
	"strings"

	"github.com/montanaflynn/stats"
)

// diffFloorS: a pair whose times are both under this is too noisy to give a time ratio.
const diffFloorS = 0.050

// DiffPair is one (family, problem, seed) present in both runs.
type DiffPair struct {
	Family        string
	Problem, Seed int
	Base, Cand    Scored
	Label         string  // fixed | new failure | still failing | same
	Unstable      bool    // listed in the unstable set
	TimeRatio     float64 // cand/base TimeS; NaN unless both ok
	PathRatio     float64 // cand/base JointLength; NaN unless both ok
}

// FamilyDiff is the paired statistics of one family over pairs ok in both runs and not unstable.
// Ratios are NaN when no pair qualifies.
type FamilyDiff struct {
	Family                          string
	N                               int
	TimeMedian, TimeP95, PathMedian float64
}

// DiffResult is a baseline-vs-candidate comparison. Unstable counts the compared pairs in the
// unstable set whose label would have been fixed or new failure: the flips that were suppressed.
// Those pairs are left out of Fixed and NewFailures (and of the statistics). NearMisses counts
// the non-unstable pairs whose candidate plan is ok but within NearMissMm of an obstacle.
type DiffResult struct {
	Pairs                                      []DiffPair
	Families                                   []FamilyDiff
	Fixed, NewFailures, StillFailing, Unstable int
	OnlyBase, OnlyCand, NearMisses             int
	MaxTimeMedian, MaxTimeP95, MaxPathMedian   float64 // NaN when no family has data
}

// Regressed reports whether the candidate has a stable new failure.
func (r DiffResult) Regressed() bool { return r.NewFailures > 0 }

type diffKey struct {
	family        string
	problem, seed int
}

// PairRecords keeps the records of base and cand whose (family, problem, seed) is in both, in
// their original order, and counts the ones dropped from each side.
func PairRecords(base, cand []Record) (b, c []Record, onlyBase, onlyCand int) {
	key := func(r Record) diffKey { return diffKey{r.Family, r.Problem, r.Seed} }
	inBase, inCand := map[diffKey]bool{}, map[diffKey]bool{}
	for _, r := range base {
		inBase[key(r)] = true
	}
	for _, r := range cand {
		inCand[key(r)] = true
	}
	for _, r := range base {
		if inCand[key(r)] {
			b = append(b, r)
		} else {
			onlyBase++
		}
	}
	for _, r := range cand {
		if inBase[key(r)] {
			c = append(c, r)
		} else {
			onlyCand++
		}
	}
	return b, c, onlyBase, onlyCand
}

// Diff pairs base and cand by (family, problem, seed), in base order, ignoring unpaired records.
func Diff(base, cand []Scored, unstable []SetEntry) DiffResult {
	skip := map[diffKey]bool{}
	for _, e := range unstable {
		skip[diffKey{e.Family, e.Problem, e.Seed}] = true
	}
	candBy := map[diffKey]Scored{}
	for _, s := range cand {
		candBy[diffKey{s.Family, s.Problem, s.Seed}] = s
	}
	var r DiffResult
	seen := map[diffKey]bool{}
	timeRatios, pathRatios := map[string][]float64{}, map[string][]float64{}
	n := map[string]int{}
	for _, b := range base {
		k := diffKey{b.Family, b.Problem, b.Seed}
		c, ok := candBy[k]
		if !ok {
			r.OnlyBase++
			continue
		}
		seen[k] = true
		p := DiffPair{
			Family: b.Family, Problem: b.Problem, Seed: b.Seed, Base: b, Cand: c,
			Unstable: skip[k], TimeRatio: math.NaN(), PathRatio: math.NaN(),
		}
		bok, cok := b.Outcome == "ok", c.Outcome == "ok"
		switch {
		case !bok && cok:
			p.Label = "fixed"
		case bok && !cok:
			p.Label = "new failure"
		case !bok && !cok:
			p.Label = "still failing"
		default:
			p.Label = "same"
		}
		if bok && cok {
			if b.TimeS > 0 {
				p.TimeRatio = c.TimeS / b.TimeS
			}
			if b.JointLength > 0 {
				p.PathRatio = c.JointLength / b.JointLength
			}
		}
		if !p.Unstable && c.NearMiss() {
			r.NearMisses++
		}
		switch {
		case p.Unstable:
			if p.Label == "fixed" || p.Label == "new failure" {
				r.Unstable++
			}
		case p.Label == "fixed":
			r.Fixed++
		case p.Label == "new failure":
			r.NewFailures++
		}
		if p.Label == "still failing" {
			r.StillFailing++
		}
		if bok && cok && !p.Unstable {
			n[p.Family]++
			if !(b.TimeS < diffFloorS && c.TimeS < diffFloorS) && !math.IsNaN(p.TimeRatio) {
				timeRatios[p.Family] = append(timeRatios[p.Family], p.TimeRatio)
			}
			if !math.IsNaN(p.PathRatio) {
				pathRatios[p.Family] = append(pathRatios[p.Family], p.PathRatio)
			}
		}
		r.Pairs = append(r.Pairs, p)
	}
	for _, s := range cand {
		if !seen[diffKey{s.Family, s.Problem, s.Seed}] {
			r.OnlyCand++
		}
	}
	r.MaxTimeMedian, r.MaxTimeP95, r.MaxPathMedian = math.NaN(), math.NaN(), math.NaN()
	for _, family := range Families {
		if n[family] == 0 {
			continue
		}
		f := FamilyDiff{
			Family: family, N: n[family],
			TimeMedian: nanStat(stats.Median, timeRatios[family]),
			TimeP95:    nanStat(func(d stats.Float64Data) (float64, error) { return stats.Percentile(d, 95) }, timeRatios[family]),
			PathMedian: nanStat(stats.Median, pathRatios[family]),
		}
		r.Families = append(r.Families, f)
		r.MaxTimeMedian = maxNaN(r.MaxTimeMedian, f.TimeMedian)
		r.MaxTimeP95 = maxNaN(r.MaxTimeP95, f.TimeP95)
		r.MaxPathMedian = maxNaN(r.MaxPathMedian, f.PathMedian)
	}
	return r
}

func nanStat(f func(stats.Float64Data) (float64, error), d []float64) float64 {
	v, err := f(d)
	if err != nil {
		return math.NaN()
	}
	return v
}

// maxNaN is the larger of a and b, ignoring NaN.
func maxNaN(a, b float64) float64 {
	if math.IsNaN(a) || b > a {
		return b
	}
	return a
}

func ratioStr(v float64, format string) string {
	if math.IsNaN(v) {
		return "n/a"
	}
	return fmt.Sprintf(format, v)
}

// Format renders the changed pairs (all with verbose), the per-family table and the SUMMARY line.
func (r DiffResult) Format(verbose bool) string {
	var b strings.Builder
	fmt.Fprintf(&b, "%d pairs compared; %d only in baseline, %d only in candidate (ignored)\n", len(r.Pairs), r.OnlyBase, r.OnlyCand)
	for _, p := range r.Pairs {
		if p.Label == "same" && !verbose {
			continue
		}
		label := p.Label
		if p.Unstable {
			label += " (unstable)"
		}
		fmt.Fprintf(&b, "%s %d seed %d: %s → %s, %s", p.Family, p.Problem, p.Seed, p.Base.Outcome, p.Cand.Outcome, label)
		if !math.IsNaN(p.TimeRatio) {
			fmt.Fprintf(&b, ", time x%.3f", p.TimeRatio)
		}
		if !math.IsNaN(p.PathRatio) {
			fmt.Fprintf(&b, ", path x%.3f", p.PathRatio)
		}
		if !math.IsNaN(p.Base.MinClearanceMm) && !math.IsNaN(p.Cand.MinClearanceMm) {
			fmt.Fprintf(&b, ", clearance %.2f → %.2f mm", p.Base.MinClearanceMm, p.Cand.MinClearanceMm)
		}
		b.WriteString("\n")
	}
	b.WriteString("\n| Family | Pairs | Time ratio median | Time ratio p95 | Path ratio median |\n| --- | ---: | ---: | ---: | ---: |\n")
	for _, f := range r.Families {
		fmt.Fprintf(&b, "| %s | %d | %s | %s | %s |\n", f.Family, f.N,
			ratioStr(f.TimeMedian, "%.3f"), ratioStr(f.TimeP95, "%.3f"), ratioStr(f.PathMedian, "%.3f"))
	}
	fmt.Fprintf(&b, "| max | - | %s | %s | %s |\n\n",
		ratioStr(r.MaxTimeMedian, "%.3f"), ratioStr(r.MaxTimeP95, "%.3f"), ratioStr(r.MaxPathMedian, "%.3f"))
	fmt.Fprintf(&b, "SUMMARY fixed=%d new_failures=%d still_failing=%d unstable=%d "+
		"max_time_median=%s max_time_p95=%s max_path_median=%s near_misses=%d\n",
		r.Fixed, r.NewFailures, r.StillFailing, r.Unstable,
		nanStr(r.MaxTimeMedian), nanStr(r.MaxTimeP95), nanStr(r.MaxPathMedian), r.NearMisses)
	return b.String()
}

func nanStr(v float64) string {
	if math.IsNaN(v) {
		return "nan"
	}
	return fmt.Sprintf("%.3f", v)
}
