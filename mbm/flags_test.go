package mbm

import "flag"

// rdk's Motion Benchmarks workflow passes these to every package under ./...; this package
// ignores them but must define them or its test binary exits with "flag provided but not defined".
var (
	_ = flag.String("name", "", "ignored; used by the root package's TestDefault")
	_ = flag.String("baselineDir", "", "ignored; used by the root package's TestScores")
	_ = flag.String("modifiedDir", "", "ignored; used by the root package's TestScores")
)
