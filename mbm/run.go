package mbm

import (
	"bufio"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"runtime/debug"
	"strings"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan/armplanning"
)

// TimeoutS is the per-plan time limit, as in MBM's published runs.
const TimeoutS = 60.0

// Tier is how much of the problem set a run covers.
type Tier struct {
	Name     string
	Problems int // problems 1..Problems of each family
	Seeds    int // seeds 1..Seeds per problem
}

// Tiers are the run sizes: pr runs on every rdk PR; full is the nightly/release run, one attempt per problem.
var Tiers = map[string]Tier{
	"pr":   {Name: "pr", Problems: 10, Seeds: 3},
	"full": {Name: "full", Problems: ProblemsPerFamily, Seeds: 1},
}

// Record is one plan, written as one JSON line.
type Record struct {
	Family    string      `json:"family"`
	Problem   int         `json:"problem"`
	Seed      int         `json:"seed"`
	Outcome   string      `json:"outcome"` // ok | timeout | error
	TimeS     float64     `json:"time_s"`
	Error     string      `json:"error,omitempty"`
	Waypoints [][]float64 `json:"waypoints,omitempty"`
}

// Meta describes the machine and software a run used.
type Meta struct {
	Tier       string `json:"tier"`
	RDK        string `json:"rdk"`
	SHA        string `json:"motion_testing_sha"`
	CPU        string `json:"cpu"`
	Cores      int    `json:"cores"`
	GoMaxProcs int    `json:"gomaxprocs"`
	Host       string `json:"host"`
	Started    string `json:"started"`
}

// Run plans problems 1..tier.Problems of each family with seeds 1..tier.Seeds and writes
// <dir>/<family>.jsonl plus <dir>/meta.json. A family's file is replaced, not appended to.
// ReadResults tolerates a truncated last line only as an error, so a killed run is visible.
func Run(ctx context.Context, tier Tier, dir string, families []string, logger logging.Logger) error {
	if logger == nil {
		logger = logging.NewBlankLogger("mbm")
	}
	if err := os.MkdirAll(dir, 0o750); err != nil {
		return err
	}
	// Keep the first process's meta (start time, host) when several per-family runs share dir.
	if _, err := os.Stat(filepath.Join(dir, "meta.json")); errors.Is(err, os.ErrNotExist) {
		if err := writeMeta(dir, newMeta(ctx, tier.Name)); err != nil {
			return err
		}
	} else if err != nil {
		return err
	}
	// Never load or save roadmaps on disk; a run must not depend on earlier runs.
	if err := os.Setenv("MOTION_ROADMAP_CACHE_DIR", ""); err != nil {
		return err
	}
	for _, family := range families {
		armplanning.ClearSeedCache()
		if err := runFamily(ctx, tier, filepath.Join(dir, family+".jsonl"), family, logger); err != nil {
			return err
		}
	}
	return nil
}

// runFamily writes each record as soon as it is planned, so a job killed mid-family (CI time
// limits) keeps everything planned so far.
func runFamily(ctx context.Context, tier Tier, path, family string, logger logging.Logger) (err error) {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	enc := json.NewEncoder(f) // unbuffered: each Encode is one write to the file
	for id := 1; id <= tier.Problems; id++ {
		p, err := Load(family, id)
		if err != nil {
			return err
		}
		for seed := 1; seed <= tier.Seeds; seed++ {
			rec := planOne(ctx, p, seed, logger)
			logger.Infof("%s %d seed %d: %s in %.3fs", family, id, seed, rec.Outcome, rec.TimeS)
			if err := enc.Encode(rec); err != nil {
				return err
			}
		}
	}
	return nil
}

func planOne(ctx context.Context, p *Problem, seed int, logger logging.Logger) Record {
	opts := armplanning.NewBasicPlannerOptions()
	opts.Timeout = TimeoutS
	opts.RandomSeed = seed
	start := time.Now()
	plan, _, err := armplanning.PlanMotion(ctx, logger, p.Request(opts))
	rec := Record{Family: p.Family, Problem: p.ID, Seed: seed, TimeS: time.Since(start).Seconds()}
	if err == nil {
		rec.Waypoints, err = plan.Trajectory().GetFrameInputs(armName)
	}
	rec.Outcome = classify(err, rec.TimeS)
	if err != nil {
		rec.Error = err.Error()
		rec.Waypoints = nil
	}
	return rec
}

// classify names a plan's outcome; a failure that used up the time limit is a timeout.
func classify(err error, tookS float64) string {
	switch {
	case err == nil:
		return "ok"
	case tookS >= 0.95*TimeoutS:
		return "timeout"
	default:
		return "error"
	}
}

func writeRecords(path string, recs []Record) (err error) {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	enc := json.NewEncoder(f)
	for _, r := range recs {
		if err := enc.Encode(r); err != nil {
			return err
		}
	}
	return nil
}

func writeMeta(dir string, m Meta) error {
	b, err := json.MarshalIndent(m, "", "  ")
	if err != nil {
		return err
	}
	return os.WriteFile(filepath.Join(dir, "meta.json"), b, 0o600)
}

// ReadResults reads every <family>.jsonl in dir, in Families order, and meta.json.
func ReadResults(dir string) ([]Record, Meta, error) {
	var meta Meta
	b, err := os.ReadFile(filepath.Join(dir, "meta.json"))
	if err != nil {
		return nil, meta, err
	}
	if err := json.Unmarshal(b, &meta); err != nil {
		return nil, meta, err
	}
	var recs []Record
	var paths []string // Families order, so reports are stable
	for _, family := range Families {
		path := filepath.Join(dir, family+".jsonl")
		if _, err := os.Stat(path); err == nil {
			paths = append(paths, path)
		}
	}
	if len(paths) == 0 {
		return nil, meta, fmt.Errorf("no results in %s", dir)
	}
	for _, path := range paths {
		got, err := readRecords(path)
		if err != nil {
			return nil, meta, err
		}
		recs = append(recs, got...)
	}
	return recs, meta, nil
}

func readRecords(path string) (recs []Record, err error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 0, 1<<20), 64<<20) // waypoint lines can be long
	for sc.Scan() {
		var r Record
		if err := json.Unmarshal(sc.Bytes(), &r); err != nil {
			return nil, fmt.Errorf("%s: %w", path, err)
		}
		recs = append(recs, r)
	}
	return recs, sc.Err()
}

func newMeta(ctx context.Context, tier string) Meta {
	m := Meta{
		Tier: tier, RDK: rdkLabel(), SHA: gitSHA(ctx), CPU: cpuModel(ctx),
		Cores: runtime.NumCPU(), GoMaxProcs: runtime.GOMAXPROCS(0),
		Started: time.Now().UTC().Format(time.RFC3339),
	}
	m.Host, _ = os.Hostname()
	return m
}

// rdkLabel prefers MBM_RDK, set by CI to "<ref>@<sha>", over what the build info can tell.
func rdkLabel() string {
	if v := os.Getenv("MBM_RDK"); v != "" {
		return v
	}
	return rdkVersion()
}

func rdkVersion() string {
	info, ok := debug.ReadBuildInfo()
	if !ok {
		return "unknown"
	}
	for _, d := range info.Deps {
		if d.Path == "go.viam.com/rdk" {
			if d.Replace != nil {
				return strings.TrimSpace(d.Version + " => " + d.Replace.Path + " " + d.Replace.Version)
			}
			return d.Version
		}
	}
	return "unknown"
}

func gitSHA(ctx context.Context) string {
	out, err := exec.CommandContext(ctx, "git", "rev-parse", "--short", "HEAD").Output()
	if err != nil {
		return "unknown"
	}
	return strings.TrimSpace(string(out))
}

func cpuModel(ctx context.Context) string {
	if b, err := os.ReadFile("/proc/cpuinfo"); err == nil {
		for _, line := range strings.Split(string(b), "\n") {
			if k, v, ok := strings.Cut(line, ":"); ok && strings.TrimSpace(k) == "model name" {
				return strings.TrimSpace(v)
			}
		}
	}
	if out, err := exec.CommandContext(ctx, "sysctl", "-n", "machdep.cpu.brand_string").Output(); err == nil {
		return strings.TrimSpace(string(out))
	}
	return runtime.GOARCH
}
