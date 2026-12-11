package mbm

import (
	"fmt"
	"io"
	"strconv"
	"strings"
)

// omplProperties are the per-run properties, OMPL's names first so Planner Arena plots them.
var omplProperties = []string{
	"time REAL", "solved BOOLEAN", "solution length REAL", "solution smoothness REAL",
	"ee path length mm REAL", "invalid BOOLEAN", "problem INTEGER",
}

// WriteOMPLLog writes one family's plans in OMPL's benchmark log format. ompl_benchmark_statistics.py
// turns these files into a Planner Arena database. Unsolved runs leave length fields empty.
func WriteOMPLLog(w io.Writer, family string, meta Meta, scored []Scored) error {
	var runs []Scored
	var total float64
	for _, s := range scored {
		if s.Family == family {
			runs = append(runs, s)
			total += s.TimeS
		}
	}
	var b strings.Builder
	b.WriteString("OMPL version 1.6.0\n")
	fmt.Fprintf(&b, "Experiment mbm_%s_panda\n", family)
	fmt.Fprintf(&b, "Running on %s\n", meta.Host)
	fmt.Fprintf(&b, "Starting at %s\n", meta.Started)
	fmt.Fprintf(&b, "<<<|\nMotionBenchMaker %s (Panda), motion-testing tier %s, rdk %s, motion-testing %s\n|>>>\n",
		family, meta.Tier, meta.RDK, meta.SHA)
	b.WriteString("<<<|\nviam_armplanning: rdk default PlannerOptions, timeout 60 s\n|>>>\n")
	b.WriteString("1 is the random seed\n")
	fmt.Fprintf(&b, "%s seconds per run\n", num(TimeoutS))
	b.WriteString("-1 MB per run\n")
	fmt.Fprintf(&b, "%d runs per planner\n", len(runs))
	fmt.Fprintf(&b, "%s seconds spent to collect the data\n", num(total))
	b.WriteString("0 enum types\n1 planners\nviam_armplanning\n0 common properties\n")
	fmt.Fprintf(&b, "%d properties for each run\n", len(omplProperties))
	for _, p := range omplProperties {
		b.WriteString(p + "\n")
	}
	fmt.Fprintf(&b, "%d runs\n", len(runs))
	for _, s := range runs {
		solved := s.Outcome == "ok"
		hasPath := s.Outcome == "ok" || s.Outcome == "invalid"
		fields := []string{
			num(s.TimeS), boolNum(solved),
			ifPath(hasPath, s.JointLength), ifPath(hasPath, s.Smoothness), ifPath(hasPath, s.EELengthMm),
			boolNum(s.Outcome == "invalid"), strconv.Itoa(s.Problem),
		}
		b.WriteString(strings.Join(fields, "; ") + "; \n")
	}
	b.WriteString(".\n")
	_, err := io.WriteString(w, b.String())
	return err
}

func num(f float64) string { return strconv.FormatFloat(f, 'g', -1, 64) }

func boolNum(v bool) string {
	if v {
		return "1"
	}
	return "0"
}

func ifPath(has bool, f float64) string {
	if !has {
		return ""
	}
	return num(f)
}
