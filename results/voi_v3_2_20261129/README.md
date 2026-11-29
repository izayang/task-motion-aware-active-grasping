# ActiveGrasp v3.2 (VOI-TAMP) Benchmark Archive (2026-11-29)

Lightweight reports, paired summaries, and figures for `ActiveGrasp v3.2 (VOI-TAMP)` (`voi_g4_full`):

- `multi400/` — Full 400-scene multi-obstacle paired benchmark (`benchmarks/occlusion/multi400.json`, 800 audited attempts across `voi_g4_full` and `random_nbv`), aligned both with the 6-method `/400` physical pickup table (`321/400 = 80.25%`, mean time `17.595 s`, 3-obstacle clutter `172/200 = 86.0%`) and same-batch strict 3-tier physical contact audit (`319/400` vs `304/400` strict part success, `8/400` vs `47/400` `observed_transit_unresolved`).
  - `report.md`
  - `summary.json`
  - `comparison_multi400.png`
  - `registration.json`
- `heldout50/` — Untouched direction-constrained held-out benchmark (`pairs 31–80` of `lazy_random_200`, 100 audited attempts): `37/50 (74.0%)` vs `35/50 (70.0%)` strict task success, median task time `16.44 s` vs `17.88 s`.
  - `report.md`
  - `summary.json`
  - `combined_80.md`
- `formal_30/` — Blind-start (`0`-pixel initial visibility) development benchmark (`pairs 1–30`, 90 audited attempts across 3 arms).
  - `report.md`
  - `summary.json`
