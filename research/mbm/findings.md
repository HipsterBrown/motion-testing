# MBM auto-research findings

## Phase 2 (2026-12-12), rdk 1fff4d79 unchanged, Apple M4 Pro, 14 cores

- **Run history changes outcomes.** armplanning keeps an unexported in-process roadmap registry with no
  reset, so a problem's path depends on which problems ran before it in the process. Warm full-family
  runs and 12-problem set runs disagreed on 3 of 12 problems; fresh processes are bit-identical.
  Core count (4 vs 14) made no difference. All research runs use `run --isolate`.
- **Isolated baseline (base-iso):** 693/700 valid. 7 invalid, no errors or timeouts:
  table_pick 80, bookshelf_small 44, bookshelf_tall 79, bookshelf_tall 89, cage 5, cage 42, cage 73.
  Collisions are a finger or link grazing (clearance 0 or the -1 collision sentinel; rdk reports no depth).
- **A/A (base-iso vs base-iso-2):** identical outcomes; paired time ratio max median 1.006, max p95
  1.023; path ratio 1.000. `unstable.set` is empty; guardrails stay at 1.10 / 1.20 / 1.05.
- **CI vs Mac:** of the CI nightly's 12 failures only bookshelf_small 44 and bookshelf_tall 79/89 fail
  on the isolated Mac baseline. The other 9 are ok here, so on this machine they guard against
  regressions; only the 7 Mac failures can count as fixed.
- **Clearance:** median 0.4-5.3 mm per family; 20-66 near misses (<1 mm) per family; cage is tightest.
- Earlier warm (non-isolated) Mac runs, kept as evidence: invalid table_pick 80, table_under_pick 42,
  bookshelf_small 44, bookshelf_tall 31/79/89, bookshelf_thin 98.
