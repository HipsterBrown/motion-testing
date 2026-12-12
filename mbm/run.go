package mbm

import (
	"bufio"
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"runtime/debug"
	"slices"
	"strconv"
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

// SetEntry is one explicit plan to run: a problem and the seed to plan it with.
type SetEntry struct {
	Family        string
	Problem, Seed int
}

// ReadSet reads a problem set file: one "<family> <problem> [seed]" per line, seed defaulting
// to 1; blank lines and # comments are ignored. Errors name the line.
func ReadSet(path string) ([]SetEntry, error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var out []SetEntry
	for i, line := range strings.Split(string(b), "\n") {
		line, _, _ = strings.Cut(line, "#")
		f := strings.Fields(line)
		if len(f) == 0 {
			continue
		}
		e := SetEntry{Family: f[0], Seed: 1}
		var perr error
		switch {
		case !slices.Contains(Families, e.Family):
			perr = fmt.Errorf("unknown family %q", e.Family)
		case len(f) < 2 || len(f) > 3:
			perr = errors.New("want <family> <problem> [seed]")
		default:
			if e.Problem, perr = strconv.Atoi(f[1]); perr == nil && (e.Problem < 1 || e.Problem > ProblemsPerFamily) {
				perr = fmt.Errorf("problem %d out of range 1..%d", e.Problem, ProblemsPerFamily)
			}
			if perr == nil && len(f) == 3 {
				e.Seed, perr = strconv.Atoi(f[2])
			}
			if perr == nil && e.Seed < 1 {
				perr = fmt.Errorf("seed %d below 1", e.Seed)
			}
		}
		if perr != nil {
			return nil, fmt.Errorf("%s line %d: %w", path, i+1, perr)
		}
		out = append(out, e)
	}
	return out, nil
}

// Run plans problems 1..tier.Problems of each family with seeds 1..tier.Seeds and writes
// <dir>/<family>.jsonl plus <dir>/meta.json. A family's file is replaced, not appended to.
// ReadResults tolerates a truncated last line only as an error, so a killed run is visible.
func Run(ctx context.Context, tier Tier, dir string, families []string, logger logging.Logger) error {
	return runTier(ctx, "", tier, dir, families, logger)
}

// RunIsolated is Run with every plan in its own child process (exe run-one), see runIsolated.
func RunIsolated(ctx context.Context, exe string, tier Tier, dir string, families []string, logger logging.Logger) error {
	return runTier(ctx, exe, tier, dir, families, logger)
}

func runTier(ctx context.Context, exe string, tier Tier, dir string, families []string, logger logging.Logger) error {
	jobs := map[string][]SetEntry{}
	for _, family := range families {
		for id := 1; id <= tier.Problems; id++ {
			for seed := 1; seed <= tier.Seeds; seed++ {
				jobs[family] = append(jobs[family], SetEntry{family, id, seed})
			}
		}
	}
	return run(ctx, exe, tier.Name, dir, families, jobs, logger)
}

// RunSet plans only the given entries, writing one <family>.jsonl per family that appears and
// meta.json with Tier = name. Entries are grouped by family, in the order each family first
// appears. dir must not already hold results (meta.json or any .jsonl), so nothing stale mixes in.
func RunSet(ctx context.Context, name string, entries []SetEntry, dir string, logger logging.Logger) error {
	return runSet(ctx, "", name, entries, dir, logger)
}

// RunSetIsolated is RunSet with every plan in its own child process (exe run-one).
func RunSetIsolated(ctx context.Context, exe, name string, entries []SetEntry, dir string, logger logging.Logger) error {
	return runSet(ctx, exe, name, entries, dir, logger)
}

func runSet(ctx context.Context, exe, name string, entries []SetEntry, dir string, logger logging.Logger) error {
	stale, err := filepath.Glob(filepath.Join(dir, "*.jsonl"))
	if err != nil {
		return err
	}
	if _, err := os.Stat(filepath.Join(dir, "meta.json")); err == nil {
		stale = append(stale, "meta.json")
	}
	if len(stale) > 0 {
		return fmt.Errorf("%s already has results (%s); pick a new name", dir, filepath.Base(stale[0]))
	}
	jobs := map[string][]SetEntry{}
	var families []string
	for _, e := range entries {
		if _, ok := jobs[e.Family]; !ok {
			families = append(families, e.Family)
		}
		jobs[e.Family] = append(jobs[e.Family], e)
	}
	return run(ctx, exe, name, dir, families, jobs, logger)
}

// run plans in this process, or when exe is set in one child process per job. A non-nil logger
// means verbose.
func run(ctx context.Context, exe, name, dir string, families []string, jobs map[string][]SetEntry, logger logging.Logger) error {
	verbose := logger != nil
	if exe != "" {
		name += "+isolated"
	}
	if logger == nil {
		logger = logging.NewBlankLogger("mbm")
	}
	if err := os.MkdirAll(dir, 0o750); err != nil {
		return err
	}
	// Keep the first process's meta (start time, host) when several per-family runs share dir.
	if _, err := os.Stat(filepath.Join(dir, "meta.json")); errors.Is(err, os.ErrNotExist) {
		if err := writeMeta(dir, newMeta(ctx, name)); err != nil {
			return err
		}
	} else if err != nil {
		return err
	}
	plan := func(j SetEntry) (Record, error) { return runChild(ctx, exe, j, verbose), nil }
	if exe == "" {
		// Never load or save roadmaps on disk; a run must not depend on earlier runs.
		if err := os.Setenv("MOTION_ROADMAP_CACHE_DIR", ""); err != nil {
			return err
		}
		plan = func(j SetEntry) (Record, error) {
			p, err := Load(j.Family, j.Problem)
			if err != nil {
				return Record{}, err
			}
			return planOne(ctx, p, j.Seed, logger), nil
		}
	}
	for _, family := range families {
		if exe == "" {
			armplanning.ClearSeedCache()
		}
		if err := runFamily(jobs[family], filepath.Join(dir, family+".jsonl"), logger, plan); err != nil {
			return err
		}
	}
	return nil
}

// PlanJob plans one job in this process, the child side of an isolated run: same setup as a
// non-isolated run (no roadmaps on disk, seed cache cleared). A nil logger discards logs.
func PlanJob(ctx context.Context, j SetEntry, logger logging.Logger) (Record, error) {
	if logger == nil {
		logger = logging.NewBlankLogger("mbm")
	}
	if err := os.Setenv("MOTION_ROADMAP_CACHE_DIR", ""); err != nil {
		return Record{}, err
	}
	armplanning.ClearSeedCache()
	p, err := Load(j.Family, j.Problem)
	if err != nil {
		return Record{}, err
	}
	return planOne(ctx, p, j.Seed, logger), nil
}

// childDeadline is a child's hard limit, far above the plan's own TimeoutS; a variable for tests.
var childDeadline = 3 * TimeoutS * time.Second

// runChild plans j in a fresh process, `exe run-one ...`, which prints one Record JSON line. Any
// failure becomes an error Record so one crash does not end the run. The child's stderr is shown
// only when verbose, but its last lines go into the error message.
func runChild(ctx context.Context, exe string, j SetEntry, verbose bool) Record {
	args := []string{"run-one", "--family", j.Family, "--problem", strconv.Itoa(j.Problem), "--seed", strconv.Itoa(j.Seed)}
	if verbose {
		args = append(args, "-v")
	}
	var stdout, stderr bytes.Buffer
	cctx, cancel := context.WithTimeout(ctx, childDeadline)
	defer cancel()
	cmd := exec.CommandContext(cctx, exe, args...) //nolint:gosec // exe is our own binary
	cmd.WaitDelay = 5 * time.Second                // a killed child's grandchildren may hold the pipes open
	cmd.Stdout = &stdout
	cmd.Stderr = &stderr
	if verbose {
		cmd.Stderr = io.MultiWriter(&stderr, os.Stderr)
	}
	err := cmd.Run()
	var rec Record
	if err == nil {
		if err = json.Unmarshal(bytes.TrimSpace(stdout.Bytes()), &rec); err != nil {
			err = fmt.Errorf("unparsable child output: %w", err)
		} else if rec.Family != j.Family || rec.Problem != j.Problem || rec.Seed != j.Seed {
			err = fmt.Errorf("child answered for %s %d seed %d, not this job", rec.Family, rec.Problem, rec.Seed)
		}
	}
	if err == nil {
		return rec
	}
	if cctx.Err() == context.DeadlineExceeded {
		err = fmt.Errorf("timed out after %v and was killed: %w", childDeadline, err)
	}
	lines := strings.Split(strings.TrimSpace(stderr.String()), "\n")
	msg := fmt.Sprintf("child process: %v: %s", err, strings.Join(lines[max(0, len(lines)-5):], " | "))
	for _, l := range lines {
		if strings.HasPrefix(l, "panic:") {
			msg += " [first " + l + "]"
			break
		}
	}
	return Record{Family: j.Family, Problem: j.Problem, Seed: j.Seed, Outcome: "error", Error: msg}
}

// runFamily writes each record as soon as it is planned, so a job killed mid-family (CI time
// limits) keeps everything planned so far.
func runFamily(jobs []SetEntry, path string, logger logging.Logger, plan func(SetEntry) (Record, error)) (err error) {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer func() { err = errors.Join(err, f.Close()) }()
	enc := json.NewEncoder(f) // unbuffered: each Encode is one write to the file
	for _, j := range jobs {
		rec, err := plan(j)
		if err != nil {
			return err
		}
		logger.Infof("%s %d seed %d: %s in %.3fs", j.Family, j.Problem, j.Seed, rec.Outcome, rec.TimeS)
		if err := enc.Encode(rec); err != nil {
			return err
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
