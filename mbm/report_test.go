package mbm

import (
	"slices"
	"strings"
	"testing"
)

func TestSummarize(t *testing.T) {
	ok := func(time float64) Scored {
		return Scored{Record: Record{Family: "cage", Outcome: "ok", TimeS: time}, JointLength: 2}
	}
	scored := []Scored{
		ok(0.5), ok(2), ok(10),
		{Record: Record{Family: "cage", Outcome: "timeout", TimeS: 60}},
		{Record: Record{Family: "cage", Outcome: "invalid", TimeS: 1}},
	}
	sums := Summarize(scored)
	if len(sums) != 1 {
		t.Fatalf("got %d summaries", len(sums))
	}
	s := sums[0]
	if s.Plans != 5 || s.Success1 != 0.2 || s.Success5 != 0.4 || s.Success60 != 0.6 || s.Invalid != 1 {
		t.Fatalf("got %+v", s)
	}
	if s.MedianOkS != 2 {
		t.Fatalf("median = %v, want 2", s.MedianOkS)
	}
}

func TestRegressions(t *testing.T) {
	base := FamilySummary{Family: "cage", Success60: 0.95, MedianOkS: 0.100, JointLength: 4}
	cases := []struct {
		name      string
		mod       FamilySummary
		judgeTime bool
		want      []string
	}{
		{"same", base, true, nil},
		{"success drop 3 points", FamilySummary{Success60: 0.92, MedianOkS: 0.1, JointLength: 4}, true, []string{"success"}},
		{"success drop 1 point", FamilySummary{Success60: 0.94, MedianOkS: 0.1, JointLength: 4}, true, nil},
		{"time +20% and +20 ms", FamilySummary{Success60: 0.95, MedianOkS: 0.120, JointLength: 4}, true, []string{"median time"}},
		{"time +20% but on pr tier", FamilySummary{Success60: 0.95, MedianOkS: 0.120, JointLength: 4}, false, nil},
		{"time +20% but only +2 ms", FamilySummary{Success60: 0.95, MedianOkS: 0.012}, true, nil},
		{"path +6%", FamilySummary{Success60: 0.95, MedianOkS: 0.1, JointLength: 4.24}, true, []string{"path length"}},
		{"invalid", FamilySummary{Success60: 0.95, MedianOkS: 0.1, JointLength: 4, Invalid: 1}, false, []string{"invalid paths"}},
		{"invalid same as baseline", FamilySummary{Success60: 0.95, MedianOkS: 0.1, JointLength: 4, Invalid: 2}, false, nil},
	}
	for _, c := range cases {
		b := base
		if c.name == "invalid same as baseline" {
			b.Invalid = 2
		}
		if c.name == "time +20% but only +2 ms" {
			b.MedianOkS = 0.010
			b.JointLength = 0
		}
		if got := regressions(b, c.mod, c.judgeTime); !slices.Equal(got, c.want) {
			t.Errorf("%s: got %v, want %v", c.name, got, c.want)
		}
	}
}

func TestMarkdownMentionsWarmCaches(t *testing.T) {
	md := Markdown(Meta{Tier: "full", RDK: "v1.19.0"}, Summarize([]Scored{{Record: Record{Family: "cage", Outcome: "ok", TimeS: 1}}}))
	for _, want := range []string{"cage", "v1.19.0", "warm"} {
		if !strings.Contains(md, want) {
			t.Errorf("markdown missing %q:\n%s", want, md)
		}
	}
}

func TestCompareMissingFamily(t *testing.T) {
	s := func(f string) FamilySummary { return FamilySummary{Family: f, Success60: 1, JointLength: 1} }
	base, mod := []FamilySummary{s("cage"), s("box")}, []FamilySummary{s("cage"), s("bookshelf_tall")}
	md, regressed := Compare(Meta{Tier: "pr"}, Meta{Tier: "full"}, base, mod)
	if !regressed {
		t.Error("missing families must count as a regression")
	}
	for _, want := range []string{
		"| box | | | | | missing in modified |", "| bookshelf_tall | | | | | missing in baseline |", "Tiers differ",
	} {
		if !strings.Contains(md, want) {
			t.Errorf("missing %q:\n%s", want, md)
		}
	}
}

// On the pr tier one plan in 30 moves success past the threshold, so flags inform but don't fail.
func TestComparePRTierIsInformational(t *testing.T) {
	base := []FamilySummary{{Family: "cage", Success60: 1, JointLength: 5}}
	mod := []FamilySummary{{Family: "cage", Success60: 29.0 / 30, JointLength: 5, Invalid: 1}}
	md, failed := Compare(Meta{Tier: "pr"}, Meta{Tier: "pr"}, base, mod)
	if failed {
		t.Error("pr-tier comparison must not fail")
	}
	if !strings.Contains(md, "success, invalid paths") || !strings.Contains(md, "informational") {
		t.Errorf("pr-tier flags must still show:\n%s", md)
	}
	if _, failed := Compare(Meta{Tier: "full"}, Meta{Tier: "full"}, base, mod); !failed {
		t.Error("full-tier comparison with the same flags must fail")
	}
}

func TestCompareIsolatedFullTierIsJudged(t *testing.T) {
	s := func(ok float64) []FamilySummary {
		return []FamilySummary{{Family: "cage", Success60: 1, JointLength: 1, MedianOkS: ok}}
	}
	if _, regressed := Compare(Meta{Tier: "full"}, Meta{Tier: "full+isolated"}, s(1), s(2)); !regressed {
		t.Error("full+isolated must judge time like full")
	}
}
