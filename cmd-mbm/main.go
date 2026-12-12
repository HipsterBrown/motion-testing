// Command cmd-mbm runs and reports the MotionBenchMaker benchmark.
//
//	cmd-mbm run [--tier=pr|full] [--family=F] [-v] <name>   plan into results/mbm/<name>
//	cmd-mbm run --set=<file> [-v] <name>                    plan only the problems listed in file
//	cmd-mbm run --isolate ...                               plan every problem in its own process (per-problem determinism)
//	cmd-mbm report <name> [<modified>]                      markdown to stdout and results/mbm/<last>/mbm.md
//	cmd-mbm diff [--unstable=<file>] [-v] <baseline> <candidate>   per-problem comparison; exits 1 on a new failure
//	cmd-mbm ompl-log <name>                                 results/mbm/<name>/ompl/<family>.log
//
// A set file has one "<family> <problem> [seed]" per line (seed defaults to 1), # starts a comment.
// --set cannot be combined with --tier or --family.
//
// A <name> without a slash means results/mbm/<name>; with a slash it is used as the directory path.
// diff pairs plans by family, problem and seed, and lists changed ones (all with -v); pairs in
// --unstable (a set file) are listed but not counted as fixed or new failures. Its last line is SUMMARY.
//
// report exits 1 when a full-tier comparison flags a regression; pr-tier flags are informational.
package main

import (
	"context"
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"path/filepath"
	"strings"
	"syscall"

	"go.viam.com/rdk/logging"

	"go.viam.com/motiontesting/mbm"
)

func main() {
	if err := realMain(); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
}

func resultsDir(name string) string {
	if strings.Contains(name, "/") {
		return name
	}
	return filepath.Join("results", "mbm", name)
}

func realMain() error {
	if len(os.Args) < 2 {
		return fmt.Errorf("usage: cmd-mbm run, report, diff or ompl-log, see the package doc")
	}
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	fset := flag.NewFlagSet(os.Args[1], flag.ExitOnError)
	tierName := fset.String("tier", "pr", "pr or full")
	family := fset.String("family", "", "run only this family")
	setFile := fset.String("set", "", "run only the problems in this file")
	unstableFile := fset.String("unstable", "", "diff: set file of unstable problems")
	verbose := fset.Bool("v", false, "log every plan")
	isolate := fset.Bool("isolate", false, "run: plan each problem in its own process")
	problem := fset.Int("problem", 0, "run-one: problem number")
	seed := fset.Int("seed", 1, "run-one: seed")
	if err := fset.Parse(os.Args[2:]); err != nil {
		return err
	}
	args := fset.Args()

	switch os.Args[1] {
	case "run-one": // hidden: child of run --isolate; prints one Record JSON line on stdout
		out := os.Stdout
		os.Stdout = os.Stderr // logs go to stderr
		var logger logging.Logger
		if *verbose {
			logger = logging.NewLogger("mbm")
		}
		rec, err := mbm.PlanJob(ctx, mbm.SetEntry{Family: *family, Problem: *problem, Seed: *seed}, logger)
		if err != nil {
			return err
		}
		return json.NewEncoder(out).Encode(rec)

	case "run":
		exe := ""
		if *isolate {
			var err error
			if exe, err = os.Executable(); err != nil {
				return err
			}
		}
		if len(args) != 1 {
			return fmt.Errorf("run needs a name")
		}
		var logger logging.Logger
		if *verbose {
			logger = logging.NewLogger("mbm")
		}
		if *setFile != "" {
			explicit := false
			fset.Visit(func(f *flag.Flag) { explicit = explicit || f.Name == "tier" || f.Name == "family" })
			if explicit {
				return fmt.Errorf("--set cannot be combined with --tier or --family")
			}
			entries, err := mbm.ReadSet(*setFile)
			if err != nil {
				return err
			}
			return mbm.RunSetIsolated(ctx, exe, "set:"+filepath.Base(*setFile), entries, resultsDir(args[0]), logger)
		}
		tier, ok := mbm.Tiers[*tierName]
		if !ok {
			return fmt.Errorf("unknown tier %q", *tierName)
		}
		families := mbm.Families
		if *family != "" {
			families = []string{*family}
		}
		return mbm.RunIsolated(ctx, exe, tier, resultsDir(args[0]), families, logger)

	case "report":
		if len(args) < 1 || len(args) > 2 {
			return fmt.Errorf("report needs one or two names")
		}
		var metas []mbm.Meta
		var sums [][]mbm.FamilySummary
		for _, name := range args {
			recs, meta, err := mbm.ReadResults(resultsDir(name))
			if err != nil {
				return err
			}
			scored, err := mbm.Score(ctx, recs, nil)
			if err != nil {
				return err
			}
			metas = append(metas, meta)
			sums = append(sums, mbm.Summarize(scored))
		}
		md := mbm.Markdown(metas[0], sums[0])
		regressed := false
		if len(args) == 2 {
			md, regressed = mbm.Compare(metas[0], metas[1], sums[0], sums[1])
			md += "\n" + mbm.Markdown(metas[1], sums[1])
		}
		if _, err := os.Stdout.WriteString(md); err != nil {
			return err
		}
		if err := os.WriteFile(filepath.Join(resultsDir(args[len(args)-1]), "mbm.md"), []byte(md), 0o600); err != nil { //nolint:gosec // CLI path
			return err
		}
		if regressed {
			os.Exit(1) //nolint:gocritic // process ends; stop() only unregisters signals
		}
		return nil

	case "diff":
		if len(args) != 2 {
			return fmt.Errorf("diff needs a baseline and a candidate")
		}
		var unstable []mbm.SetEntry
		if *unstableFile != "" {
			var err error
			if unstable, err = mbm.ReadSet(*unstableFile); err != nil {
				return err
			}
		}
		var recs [2][]mbm.Record
		for i, name := range args {
			var err error
			if recs[i], _, err = mbm.ReadResults(resultsDir(name)); err != nil {
				return err
			}
		}
		// Score only the paired plans: scoring is ~1 s per plan.
		baseRecs, candRecs, onlyBase, onlyCand := mbm.PairRecords(recs[0], recs[1])
		var both [2][]mbm.Scored
		for i, rs := range [2][]mbm.Record{baseRecs, candRecs} {
			var err error
			if both[i], err = mbm.Score(ctx, rs, nil); err != nil {
				return err
			}
		}
		res := mbm.Diff(both[0], both[1], unstable)
		res.OnlyBase, res.OnlyCand = onlyBase, onlyCand
		if _, err := os.Stdout.WriteString(res.Format(*verbose)); err != nil {
			return err
		}
		if res.Regressed() {
			os.Exit(1)
		}
		return nil

	case "ompl-log":
		if len(args) != 1 {
			return fmt.Errorf("ompl-log needs a name")
		}
		recs, meta, err := mbm.ReadResults(resultsDir(args[0]))
		if err != nil {
			return err
		}
		scored, err := mbm.Score(ctx, recs, nil)
		if err != nil {
			return err
		}
		dir := filepath.Join(resultsDir(args[0]), "ompl")
		if err := os.MkdirAll(dir, 0o750); err != nil { //nolint:gosec // CLI path
			return err
		}
		for _, s := range mbm.Summarize(scored) {
			f, err := os.Create(filepath.Join(dir, s.Family+".log")) //nolint:gosec // CLI path
			if err != nil {
				return err
			}
			err = mbm.WriteOMPLLog(f, s.Family, meta, scored)
			if cerr := f.Close(); err == nil {
				err = cerr
			}
			if err != nil {
				return err
			}
		}
		return nil
	}
	return fmt.Errorf("unknown command %q", os.Args[1])
}
