package mbm

import (
	"fmt"
	"math"
	"strings"

	"github.com/montanaflynn/stats"
)

// FamilySummary aggregates one family's scored plans. Times and path metrics are over
// successful plans only, as MBM and VAMP report them; the success fractions carry failures.
type FamilySummary struct {
	Family                        string
	Plans, Invalid                int
	Success1, Success5, Success60 float64 // fraction of plans
	MeanOkS, MedianOkS, P95OkS    float64
	JointLength, EELengthMm       float64 // medians
	Smoothness                    float64 // median
	MedianClearanceMm             float64 // median min clearance over ok plans; NaN when none
	NearMisses                    int     // ok plans with clearance under NearMissMm
}

// Summarize groups scored plans by family, in Families order.
func Summarize(scored []Scored) []FamilySummary {
	byFamily := map[string][]Scored{}
	for _, s := range scored {
		byFamily[s.Family] = append(byFamily[s.Family], s)
	}
	var out []FamilySummary
	for _, family := range Families {
		if plans, ok := byFamily[family]; ok {
			out = append(out, summarize(family, plans))
		}
	}
	return out
}

func summarize(family string, plans []Scored) FamilySummary {
	s := FamilySummary{Family: family, Plans: len(plans)}
	var err error
	var times, joint, ee, smooth, clearances stats.Float64Data
	for _, p := range plans {
		if p.Outcome == "invalid" {
			s.Invalid++
		}
		if p.Outcome == "ok" && !math.IsNaN(p.MinClearanceMm) && !math.IsInf(p.MinClearanceMm, 0) {
			clearances = append(clearances, p.MinClearanceMm)
		}
		if p.NearMiss() {
			s.NearMisses++
		}
		if p.SucceededWithin(1) {
			s.Success1++
		}
		if p.SucceededWithin(5) {
			s.Success5++
		}
		if p.SucceededWithin(TimeoutS) {
			s.Success60++
			times = append(times, p.TimeS)
			joint = append(joint, p.JointLength)
			ee = append(ee, p.EELengthMm)
			smooth = append(smooth, p.Smoothness)
		}
	}
	n := float64(len(plans))
	s.Success1, s.Success5, s.Success60 = s.Success1/n, s.Success5/n, s.Success60/n
	// stats returns an error only for empty input; zero is the right value then.
	s.MeanOkS, _ = stats.Mean(times)
	s.MedianOkS, _ = stats.Median(times)
	s.P95OkS, _ = stats.Percentile(times, 95)
	s.JointLength, _ = stats.Median(joint)
	s.EELengthMm, _ = stats.Median(ee)
	s.Smoothness, _ = stats.Median(smooth)
	if s.MedianClearanceMm, err = stats.Median(clearances); err != nil {
		s.MedianClearanceMm = math.NaN()
	}
	return s
}

const tableHeader = "| Family | Plans | Success @1s | @5s | @60s " +
	"| Median time (ms) | p95 time (ms) | Mean time (ms) " +
	"| Joint length (rad) | EE length (mm) | Smoothness | Invalid | Median clearance (mm) | Near misses |\n" +
	"| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n"

// Markdown renders one run's summaries.
func Markdown(meta Meta, sums []FamilySummary) string {
	var b strings.Builder
	fmt.Fprintf(&b, "## MotionBenchMaker (Panda), tier `%s`\n\n", meta.Tier)
	fmt.Fprintf(&b, "rdk %s · motion-testing %s · %s, %d cores (GOMAXPROCS %d) · started %s\n\n",
		meta.RDK, meta.SHA, meta.CPU, meta.Cores, meta.GoMaxProcs, meta.Started)
	b.WriteString("Times and path metrics are over successful plans; a near miss is an ok plan that gets within 1 mm of an obstacle. " +
		"Problems in a family run in a fixed order in one process, " +
		"so armplanning's in-process roadmap is warm after the first problem; MBM and VAMP numbers are cold per problem.\n\n")
	b.WriteString(tableHeader)
	for _, s := range sums {
		fmt.Fprintf(&b, "| %s | %d | %s | %s | %s | %.1f | %.1f | %.1f | %.2f | %.0f | %.3f | %d | %s | %d |\n",
			s.Family, s.Plans, pct(s.Success1), pct(s.Success5), pct(s.Success60),
			s.MedianOkS*1000, s.P95OkS*1000, s.MeanOkS*1000, s.JointLength, s.EELengthMm, s.Smoothness, s.Invalid,
			ratioStr(s.MedianClearanceMm, "%.2f"), s.NearMisses)
	}
	return b.String()
}

// Compare renders baseline vs modified per family and reports whether the comparison fails.
// Flags are always shown, but only the full tier fails: on the pr tier one plan out of 30 moves
// success by more than the 2-point threshold, a grazing contact can flip a plan's re-check verdict
// between CPUs, and shared CI runners are too noisy for timing.
func Compare(baseMeta, modMeta Meta, base, mod []FamilySummary) (string, bool) {
	judgeTime := strings.TrimSuffix(modMeta.Tier, "+isolated") == "full"
	baseByFamily, modByFamily := map[string]FamilySummary{}, map[string]FamilySummary{}
	for _, s := range base {
		baseByFamily[s.Family] = s
	}
	for _, s := range mod {
		modByFamily[s.Family] = s
	}
	var b strings.Builder
	fmt.Fprintf(&b, "## MotionBenchMaker (Panda): %s vs %s, tier `%s`\n\n", baseMeta.RDK, modMeta.RDK, modMeta.Tier)
	if baseMeta.Tier != modMeta.Tier {
		fmt.Fprintf(&b, "Tiers differ: baseline ran `%s`, modified ran `%s`.\n\n", baseMeta.Tier, modMeta.Tier)
	}
	if !judgeTime {
		b.WriteString("Flags are informational on this tier and times are not judged; the full tier gates.\n\n")
	}
	b.WriteString("| Family | Success @60s | Median time (ms) | Joint length (rad) | Invalid | Flags |\n" +
		"| --- | ---: | ---: | ---: | ---: | --- |\n")
	regressed := false
	for _, family := range Families {
		bs, inBase := baseByFamily[family]
		m, inMod := modByFamily[family]
		if !inBase && !inMod {
			continue
		}
		if !inBase || !inMod {
			side := "baseline"
			if inBase {
				side = "modified"
			}
			regressed = true
			fmt.Fprintf(&b, "| %s | | | | | missing in %s |\n", family, side)
			continue
		}
		flags := regressions(bs, m, judgeTime)
		regressed = regressed || len(flags) > 0
		fmt.Fprintf(&b, "| %s | %s → %s | %.1f → %.1f | %.2f → %.2f | %d → %d | %s |\n",
			m.Family, pct(bs.Success60), pct(m.Success60), bs.MedianOkS*1000, m.MedianOkS*1000,
			bs.JointLength, m.JointLength, bs.Invalid, m.Invalid, strings.Join(flags, ", "))
	}
	return b.String(), regressed && judgeTime
}

// regressions applies the spec's rule: success down more than 2 points; median time up more than
// 10% and more than 5 ms (when judged); joint path length up more than 5%; more invalid paths than the baseline.
func regressions(base, mod FamilySummary, judgeTime bool) []string {
	var r []string
	if (base.Success60-mod.Success60)*100 > 2+1e-9 {
		r = append(r, "success")
	}
	if judgeTime && mod.MedianOkS > base.MedianOkS*1.10 && mod.MedianOkS-base.MedianOkS > 0.005 {
		r = append(r, "median time")
	}
	if base.JointLength > 0 && mod.JointLength > base.JointLength*1.05 {
		r = append(r, "path length")
	}
	if mod.Invalid > base.Invalid {
		r = append(r, "invalid paths")
	}
	return r
}

func pct(f float64) string { return fmt.Sprintf("%.0f%%", f*100) }
