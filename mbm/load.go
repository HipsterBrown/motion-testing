// Package mbm runs Viam's arm planner on the MotionBenchMaker (MBM) Panda problem set and scores
// the results, so they can be compared with published MoveIt/OMPL and VAMP numbers.
package mbm

import (
	"path/filepath"
	"runtime"
	"sync"

	"go.viam.com/rdk/referenceframe"
)

// armName is the Panda's frame name in every frame system we build.
const armName = "arm"

// dataDir is this package's data folder. Resolved from the source path so the CLI works from any
// working directory; it is always built from source.
func dataDir() string {
	_, file, _, ok := runtime.Caller(0)
	if !ok {
		panic("mbm: cannot locate source directory")
	}
	return filepath.Join(filepath.Dir(file), "data")
}

// pandaModel loads the Panda once per process; models are immutable and safe to share.
var pandaModel = sync.OnceValues(func() (referenceframe.Model, error) {
	return referenceframe.KinematicModelFromFile(filepath.Join(dataDir(), "panda", "panda.urdf"), armName)
})

// geometryLabel is the label rdk gives a URDF link's collision geometry inside the arm model.
func geometryLabel(link string) string {
	return armName + ":" + link
}
