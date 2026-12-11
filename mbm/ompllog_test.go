package mbm

import (
	"strings"
	"testing"
)

func TestOMPLLog(t *testing.T) {
	meta := Meta{Tier: "full", RDK: "v1.19.0", SHA: "abc1234", Host: "bench", Started: "2026-12-11T00:00:00Z"}
	scored := []Scored{
		{Record: Record{Family: "cage", Problem: 1, Seed: 1, Outcome: "ok", TimeS: 0.25}, JointLength: 3.5, Smoothness: 0.125, EELengthMm: 800},
		{Record: Record{Family: "cage", Problem: 2, Seed: 1, Outcome: "timeout", TimeS: 60}},
		{Record: Record{Family: "cage", Problem: 3, Seed: 1, Outcome: "invalid", TimeS: 1.5}, JointLength: 2, Smoothness: 0.5, EELengthMm: 400},
	}
	var b strings.Builder
	if err := WriteOMPLLog(&b, "cage", meta, scored); err != nil {
		t.Fatal(err)
	}
	want := `OMPL version 1.6.0
Experiment mbm_cage_panda
Running on bench
Starting at 2026-12-11T00:00:00Z
<<<|
MotionBenchMaker cage (Panda), motion-testing tier full, rdk v1.19.0, motion-testing abc1234
|>>>
<<<|
viam_armplanning: rdk default PlannerOptions, timeout 60 s
|>>>
1 is the random seed
60 seconds per run
-1 MB per run
3 runs per planner
61.75 seconds spent to collect the data
0 enum types
1 planners
viam_armplanning
0 common properties
7 properties for each run
time REAL
solved BOOLEAN
solution length REAL
solution smoothness REAL
ee path length mm REAL
invalid BOOLEAN
problem INTEGER
3 runs
0.25; 1; 3.5; 0.125; 800; 0; 1; 
60; 0; ; ; ; 0; 2; 
1.5; 0; 2; 0.5; 400; 1; 3; 
.
`
	if b.String() != want {
		t.Fatalf("got:\n%s\nwant:\n%s", b.String(), want)
	}
}
