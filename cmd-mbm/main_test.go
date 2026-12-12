package main

import (
	"os/exec"
	"path/filepath"
	"testing"

	"go.viam.com/motiontesting/mbm"
)

func TestIsolatedRunEndToEnd(t *testing.T) {
	if testing.Short() {
		t.Skip("builds the binary and plans in child processes")
	}
	exe := filepath.Join(t.TempDir(), "cmd-mbm")
	if out, err := exec.CommandContext(t.Context(), "go", "build", "-o", exe, ".").CombinedOutput(); err != nil {
		t.Fatalf("%v: %s", err, out)
	}
	dir := t.TempDir()
	entries := []mbm.SetEntry{{Family: "table_pick", Problem: 1, Seed: 1}, {Family: "table_pick", Problem: 2, Seed: 1}}
	if err := mbm.RunSetIsolated(t.Context(), exe, "set:e2e", entries, dir, nil); err != nil {
		t.Fatal(err)
	}
	recs, meta, err := mbm.ReadResults(dir)
	if err != nil {
		t.Fatal(err)
	}
	if meta.Tier != "set:e2e+isolated" || len(recs) != 2 || recs[0].Problem != 1 || recs[1].Problem != 2 {
		t.Fatalf("meta %+v recs %+v", meta, recs)
	}
	for _, r := range recs {
		if r.Outcome != "ok" {
			t.Errorf("got %+v", r)
		}
	}
}
