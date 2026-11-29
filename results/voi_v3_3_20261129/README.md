# ActiveGrasp v3.3 (VOI-TAMP v3.3) Benchmark Archive (2026-11-29)

Lightweight reports, paired bootstrap summaries, and figures for `ActiveGrasp v3.3 (VOI-TAMP v3.3)`:

- `multi400/` — Full 400-scene multi-obstacle benchmark (`benchmarks/occlusion/multi400.json`, 400 strictly audited attempts):
  - **Physical pickup**: `326/400 (81.50%)` (#1 across all 7 methods; `+5.25 pp [+1.00, +9.50]` vs `Random-NBV` `305/400`, surpassing `Focused` `321/400` while faster on joint pickups `-0.55 s [-0.96, -0.15]`).
  - **Strict part-compliant task success**: `322/400 (80.5%)` vs `Random-NBV` `304/400 (76.0%)` (`+4.50 pp [+0.25, +8.75]`).
  - **Clean task success (zero incidental contact)**: `142/400 (35.5%)` vs `Random-NBV` `121/400 (30.2%)` (`+5.25 pp [+1.75, +8.75]`) and vs `ActiveGrasp v3.2` `104/400 (26.0%)` (`+9.50 pp [+5.50, +13.50]`).
  - Files: `report.md`, `summary.json`, `comparison_multi400_v3_3.png`, `registration.json`.
- `gate24/` — 24-scene diagnostic verification gate (`report.md`).
