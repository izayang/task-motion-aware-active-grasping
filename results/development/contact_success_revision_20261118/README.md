> Superseded by the [finger-scale contact rule](../contact_success_finger_scale_20261118/README.md).

# Revised contact evaluation for five objects

We evaluated existing trajectories again without rerunning grasping. Previous reports and logs remain available. Future reports use the revised rule.

The previous rule required 80% of each finger’s force on every frame of the final 0.5 s. A contact counted if the region was within 8 mm and no more than 2 mm farther than the closest surface.

Hammer assets and records remain available outside the active set. The comparison includes 104 complete trials across five objects and 13 historical part tasks, 52 per arm.

| Method | Stable pickup | Previous rule 5 mm / 80% | Revised criterion ·  8 mm / 2 mm Part tolerance / 80% |
|---|---:|---:|---:|
| Previous score | 32/52 | 28/52 | 31/52 |
| Focused view score | 31/52 | 28/52 | 31/52 |

The same criterion applies to every object and policy. Differences arise from reevaluation alone. The executor, network, view policy and collision settings are unchanged.

| Object | Part task | Previous policy, old → new | Focused policy, old → new |
|---|---|---:|---:|
| Mug | Mug handle only | 3/4 → 3/4 | 2/4 → 2/4 |
| Mug | Outer wall only | 1/4 → 4/4 | 2/4 → 4/4 |
| Mug | Outer and inner walls | 3/4 → 3/4 | 4/4 → 4/4 |
| Screwdriver | Handle only | 3/4 → 3/4 | 3/4 → 3/4 |
| Screwdriver | Metal shaft and tip | 1/4 → 1/4 | 2/4 → 2/4 |
| Spatula | Handle only | 2/4 → 2/4 | 1/4 → 1/4 |
| Spatula | Blade only | 0/4 → 0/4 | 0/4 → 0/4 |
| Spatula | Handle and stem | 2/4 → 2/4 | 2/4 → 2/4 |
| Wooden spoon | Handle only | 3/4 → 3/4 | 2/4 → 2/4 |
| Wooden spoon | Spoon bowl only | 2/4 → 2/4 | 1/4 → 2/4 |
| Wooden spoon | Handle and neck | 2/4 → 2/4 | 4/4 → 4/4 |
| Bottle | Bottle body only | 2/4 → 2/4 | 1/4 → 1/4 |
| Bottle | Cap and nozzle only | 4/4 → 4/4 | 4/4 → 4/4 |

## Changed outcomes

| ID | Method | Object / Part | Minimum fraction under previous rule | Minimum fraction under revised rule |
|---:|---|---|---|---|
| 3 | Focused view score | Mug / Outer wall only | 0.0% / 100.0% | 100.0% / 100.0% |
| 10 | Previous score | Mug / Outer wall only | 0.0% / 100.0% | 100.0% / 100.0% |
| 63 | Focused view score | Mug / Outer wall only | 100.0% / 70.0% | 100.0% / 100.0% |
| 64 | Previous score | Mug / Outer wall only | 0.0% / 100.0% | 100.0% / 100.0% |
| 70 | Previous score | Mug / Outer wall only | 59.3% / 100.0% | 100.0% / 100.0% |
| 103 | Focused view score | Wooden spoon / Spoon bowl only | 27.9% / 100.0% | 100.0% / 100.0% |

## Verification

Distances use logged contacts in model coordinates and the annotated surfaces after execution.
We first reproduced the earlier 5 mm / 80% outcomes, then applied the revised rule. All 104 earlier outcomes matched. No object-specific or policy-specific thresholds were used.

```bash
source tools/env.sh
env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" scripts/part_grasp/review_contact_success.py \
  --records outputs/catalog_coverage_20261118/combined/analysis/evaluation_records.json \
  --output results/contact_success_revision_20261118
```

## Validation

Five regression checks passed. A replay of historical trial 3 exercised the audit and paired report. A dry run registered 104 attempts across five objects and 13 tasks. Original recordings were unchanged. See validation.json.
