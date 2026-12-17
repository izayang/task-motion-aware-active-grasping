# Saved occlusion scenes

Each JSON file specifies a fixed trial order, object and screen transforms, scale, starting joint configuration, requested labels and generator seeds. The runner materializes a plan without resampling layouts. The [scene checksums](checksums.json), [mesh and physics metadata](assets.json), [annotations](annotations/) and [screen models](screens/) travel with the suite.

| Suite | Screens | Light [20%, 40%) | Moderate [40%, 60%) | Heavy [60%, 80%) |
| --- | ---: | ---: | ---: | ---: |
| [single100](single100.json) | 1 | 33 | 33 | 34 |
| [multi50](multi50.json) | 2–3 | 16 | 17 | 17 |
| [multi400](multi400.json) | 2–3 | 133 | 133 | 134 |

Bands use initial **whole-object occlusion**. The separate `calibration_part_occlusion` field measures the requested surface. The two quantities can differ substantially when a narrow handle lies behind a screen.

## Reproduce a suite

For an asset check, use Python 3 with PyYAML. For simulation, first complete [environment setup](../../docs/setup.md). Run these commands at the repository root.

```bash
python3 benchmarks/occlusion/prepare.py --suite multi400 --check-only
```

```bash
source tools/env.sh
run_dir="$PWD/outputs/focused400_repeat"
python benchmarks/occlusion/prepare.py --suite multi400 --output "$run_dir"
bash scripts/part_grasp/run.sh "$run_dir" 11840
```

Registration creates the output directory and refuses to reuse an existing one. The default uses [focused scoring](../../cfg/contact_regions/approach_repair.json). Pass `--method geometry`, `--method region`, `--method focused` or `--method coupled` to `prepare.py` to select a policy on the same backend. Use a separate directory per method. Saved trials include historical settings, so inspect the materialized `experiment_plan.json` for the actual overrides.

## Sampling and labels

- **multi400** contains 100 previously admitted layouts and 300 additional layouts selected before grasp outcomes were known. Each object appears 80 times. Each of the ten part requests appears 40 times. Exactly 200 scenes have two screens and 200 have three. A geometrically open corridor does not guarantee arm feasibility.
- **single100** and **multi50** have 20 and 10 cases per object respectively. The latter is the original 50-case batch. It is distinct from the later 100 multi-screen layouts.
- **Mug labels** are handle (1) and body (2). The body includes both walls, the rim and the base. An inner/outer finger split is optional. In the older files, merged mug-body cases store the old part measurement under `historical_calibration_part_occlusion` and leave the new part field empty. Whole-object bands are unaffected. The 100-case set contains seven handle and 13 body requests. The 50-case set contains four and six.
- Only visible labels reach the online policy. The simulator and offline evaluation retain the full model.

[Reference pickup results](../../results/github_views_new_backend400_20261126/README.md) · [Audited part results on another backend](../../results/nightly2000_20261129/README.md) · [All comparisons](../../results/README.md)
