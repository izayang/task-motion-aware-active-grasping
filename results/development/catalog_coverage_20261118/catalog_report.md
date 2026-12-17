# Six objects and 15 part requests

Two policies, two orientations (0° and 90°) and two repeats gave 120 registered attempts. One run was interrupted and 119 completed.

Both policies share compiled scoring, GraspGen weights, part proposals, execution, 12-frame stability, 0.8 quality, 0.25 motion weight and table cost. Only part scale, weaker-side evidence and local visibility differ. Path scoring was off. Neither arm is upstream ActiveGrasp.

The primary rule requires a stable lift and at least 80% of each finger’s force in the requested region on every frame of the final 0.5 s, with 5 mm mapping tolerance. The report also evaluates 3 mm and two alternative force thresholds.

| Method | Pickup | Primary part success | Legacy strict success | Mean over completed records / s | 30 s task deadline |
|---|---:|---:|---:|---:|---:|
| Earlier score + fast backend | 37/60 | 33/60 | 30/60 | 17.92 | 33/60 |
| Focused score + fast backend | 39/60 | 36/60 | 33/60 | 18.42 | 35/60 |

## Objects and parts

Cells show part successes / attempts (pickups). Four runs per task and method support screening only.

| Object | Requested part | Original part successes/attempts (pickups) | Focused part successes/attempts (pickups) | Original mean, complete runs / s | Focused mean, complete runs / s |
|---|---|---:|---:|---:|---:|
| Mug | Mug handle only | 3/4 (3) | 2/4 (2) | 19.35 | 18.37 |
| Mug | Outer wall only | 1/4 (4) | 2/4 (4) | 18.58 | 18.37 |
| Mug | Outer and inner walls | 3/4 (3) | 4/4 (4) | 20.56 | 19.51 |
| Screwdriver | Handle only | 3/4 (3) | 3/4 (3) | 18.38 | 18.10 |
| Screwdriver | Metal shaft and tip | 1/4 (1) | 2/4 (2) | 19.66 | 18.24 |
| Hammer | Wooden handle only | 3/4 (3) | 4/4 (4) | 20.61 | 22.43 |
| Hammer | Hammer head only | 2/4 (2) | 4/4 (4) | 18.79 | 25.23 |
| Spatula | Handle only | 2/4 (2) | 1/4 (1) | 15.36 | 15.64 |
| Spatula | Blade only | 0/4 (0) | 0/4 (0) | 15.46 | 15.67 |
| Spatula | Handle and stem | 2/4 (2) | 2/4 (2) | 16.27 | 16.08 |
| Wooden spoon | Handle only | 3/4 (3) | 2/4 (2) | 16.99 | 15.96 |
| Wooden spoon | Spoon bowl only | 2/4 (2) | 1/4 (2) | 18.79 | 19.79 |
| Wooden spoon | Handle and neck | 2/4 (2) | 4/4 (4) | 17.37 | 18.21 |
| Bottle | Bottle body only | 2/4 (3) | 1/4 (1) | 17.06 | 19.18 |
| Bottle | Cap and nozzle only | 4/4 (4) | 4/4 (4) | 16.33 | 15.45 |

## Pairs and controls

- Of 60 pairs, both passed 24, the earlier score alone passed nine and the focused score alone passed 12.
- Focused minus earlier mean time on joint successes was −0.31 s.
- Initial joint and object pose differences were zero.
- Among 59 complete pairs, the earlier arm alone passed nine, focused alone passed 11 and both failed 15.
- The audit checked 155 registered file hashes and verified the settings.
- Initial revision`e1bd94aa1b09baca5f74eccd63a4cbaf76058fe6`, Online code unchanged. Experiment seed `2026111819`.
- Every scene has external occlusion of varying severity. Before registration, overlapping screens moved along negative X in 1 cm steps to reach at least 5 mm clearance. Both arms share the revised layouts. See scene_setup_audit.json.
- Grasp planning uses a relaxed map with physical collisions enabled. Camera planning uses measured geometry. These data give no safety guarantee in unknown space.
- Preannotated models provide visible labels only. Fusion retains past observations. This batch excludes segmentation and pose estimation error. The view score never uses the full mesh.
- Fused frames accumulate during motion. Execution depends on candidate evidence and stability. Repeats at two fixed orientations add no new layouts.
- An offline visualization export used one CPU thread during early trials. No other GPU inference ran concurrently. Wall times reflect the actual workload.
- Object scale, contact geometry and part size vary. The shared 0.3 m TSDF can clip long tools.

## Criterion sensitivity

| Method | 3 mm All contacts | 5 mm All contacts | 50% Dominant contact | 80% Dominant contact | 90% Dominant contact |
|---|---:|---:|---:|---:|---:|
| Earlier score + fast backend | 30 | 33 | 34 | 33 | 33 |
| Focused score + fast backend | 33 | 36 | 37 | 36 | 36 |

## Immediate failure under the primary criterion

| ID | Object / Part | Method | Recorded evidence |
|---:|---|---|---|
| 3 | Mug / Outer wall only | Focused score + fast backend | Lifted, Minimum target force per finger 0.0%/100.0%, Failed 80%. |
| 8 | Mug / Mug handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 10 | Mug / Outer wall only | Earlier score + fast backend | Lifted, Minimum target force per finger 0.0%/100.0%, Failed 80%. |
| 13 | Screwdriver / Handle only | Focused score + fast backend | Execution stage · failed, Occluder contact, Table contact (Associative evidence, Causality untested). |
| 15 | Screwdriver / Metal shaft and tip | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5 |
| 16 | Screwdriver / Metal shaft and tip | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5 |
| 19 | Screwdriver / Metal shaft and tip | Earlier score + fast backend | Execution stage · failed, Occluder contact, Table contact (Associative evidence, Causality untested). |
| 27 | Hammer / Hammer head only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 10, Robot–table link 5, Robot–table link 6 |
| 29 | Spatula / Handle only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 8 |
| 30 | Spatula / Handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 5, Robot–table link 6, Robot–table link 8, Robot–table link 9 |
| 31 | Spatula / Blade only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 8 |
| 32 | Spatula / Blade only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 8 |
| 33 | Spatula / Handle and stem | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 2, Robot–table link 4, Robot–table link 5 |
| 34 | Spatula / Handle and stem | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 5, Robot–table link 6, Robot–table link 8, Robot–table link 10 |
| 35 | Spatula / Handle only | Focused score + fast backend | Execution stage · failed, Occluder contact, Table contact (Associative evidence, Causality untested). |
| 37 | Spatula / Blade only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 38 | Spatula / Blade only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 41 | Wooden spoon / Handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–table link 9, Robot–table link 10 |
| 43 | Wooden spoon / Spoon bowl only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 9 |
| 44 | Wooden spoon / Spoon bowl only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 9 |
| 45 | Wooden spoon / Handle and neck | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–occluder link 8, Robot–table link 9, Robot–table link 10 |
| 47 | Wooden spoon / Handle only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link -1, Robot–occluder link 4, Robot–occluder link 5, Robot–table link 9, Robot–table link 10 |
| 53 | Bottle / Bottle body only | Earlier score + fast backend | Execution stage · failed, Occluder contact recorded (Associative evidence, Causality untested). |
| 54 | Bottle / Bottle body only | Focused score + fast backend | Execution stage · failed, Occluder contact recorded (Associative evidence, Causality untested). |
| 57 | Bottle / Bottle body only | Focused score + fast backend | Execution stage · failed, Occluder contact recorded (Associative evidence, Causality untested). |
| 63 | Mug / Outer wall only | Focused score + fast backend | Lifted, Minimum target force per finger 100.0%/70.0%, Failed 80%. |
| 64 | Mug / Outer wall only | Earlier score + fast backend | Lifted, Minimum target force per finger 0.0%/100.0%, Failed 80%. |
| 67 | Mug / Mug handle only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 68 | Mug / Mug handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 8 |
| 70 | Mug / Outer wall only | Earlier score + fast backend | Lifted, Minimum target force per finger 59.3%/100.0%, Failed 80%. |
| 72 | Mug / Outer and inner walls | Earlier score + fast backend | Execution stage · failed, Table contact recorded (Associative evidence, Causality untested). |
| 75 | Screwdriver / Metal shaft and tip | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5 |
| 76 | Screwdriver / Metal shaft and tip | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5 |
| 78 | Screwdriver / Handle only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 5, Robot–occluder link 8, Robot–occluder link 10 |
| 87 | Hammer / Hammer head only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link -1, Robot–occluder link 5, Robot–table link 3, Robot–table link 4, Robot–table link 5 |
| 89 | Spatula / Handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 5 |
| 90 | Spatula / Handle only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 5 |
| 91 | Spatula / Blade only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 8 |
| 92 | Spatula / Blade only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8 |
| 93 | Spatula / Handle and stem | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 4, Robot–table link 5 |
| 94 | Spatula / Handle and stem | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 3, Robot–table link 4, Robot–table link 5, Robot–table link 9, Robot–table link 10 |
| 97 | Spatula / Blade only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 98 | Spatula / Blade only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 103 | Wooden spoon / Spoon bowl only | Focused score + fast backend | Lifted, Minimum target force per finger 27.9%/100.0%, Failed 80%. |
| 105 | Wooden spoon / Handle and neck | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–table link 9 |
| 107 | Wooden spoon / Handle only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with an occluder link 4, Robot–occluder link 5, Robot–table link 9, Robot–table link 10 |
| 109 | Wooden spoon / Spoon bowl only | Focused score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 110 | Wooden spoon / Spoon bowl only | Earlier score + fast backend | Execution incomplete. This phase recorded robot contact with the table link 8, Robot–table link 10 |
| 114 | Bottle / Bottle body only | Earlier score + fast backend | Lifted, Minimum target force per finger 0.0%/0.0%, Failed 80%. |
| 117 | Bottle / Bottle body only | Focused score + fast backend | Execution stage · failed, Occluder contact recorded (Associative evidence, Causality untested). |

## Individual trials

| ID | Object / Part | Orientation | Repeat | Method | Pickup | Part success | s | Fused frames | View decisions |
|---:|---|---|---:|---|---|---|---:|---:|---:|
| 1 | Mug / Mug handle only | 025_mug_yaw000_external | 1 | Earlier score + fast backend | True | True | 20.49 | 29 | 2 |
| 2 | Mug / Mug handle only | 025_mug_yaw000_external | 1 | Focused score + fast backend | True | True | 22.12 | 36 | 2 |
| 3 | Mug / Outer wall only | 025_mug_yaw000_external | 1 | Focused score + fast backend | True | False | 18.67 | 22 | 1 |
| 4 | Mug / Outer wall only | 025_mug_yaw000_external | 1 | Earlier score + fast backend | True | True | 17.90 | 17 | 1 |
| 5 | Mug / Outer and inner walls | 025_mug_yaw000_external | 1 | Focused score + fast backend | True | True | 19.06 | 24 | 1 |
| 6 | Mug / Outer and inner walls | 025_mug_yaw000_external | 1 | Earlier score + fast backend | True | True | 20.94 | 24 | 2 |
| 7 | Mug / Mug handle only | 025_mug_yaw090_external | 1 | Earlier score + fast backend | True | True | 19.57 | 26 | 1 |
| 8 | Mug / Mug handle only | 025_mug_yaw090_external | 1 | Focused score + fast backend | False | False | 17.07 | 32 | 2 |
| 9 | Mug / Outer wall only | 025_mug_yaw090_external | 1 | Focused score + fast backend | True | True | 17.22 | 16 | 1 |
| 10 | Mug / Outer wall only | 025_mug_yaw090_external | 1 | Earlier score + fast backend | True | False | 19.27 | 15 | 1 |
| 11 | Mug / Outer and inner walls | 025_mug_yaw090_external | 1 | Earlier score + fast backend | True | True | 20.15 | 18 | 1 |
| 12 | Mug / Outer and inner walls | 025_mug_yaw090_external | 1 | Focused score + fast backend | True | True | 18.12 | 18 | 1 |
| 13 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw000_external | 1 | Focused score + fast backend | False | False | 17.10 | 12 | 1 |
| 14 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw000_external | 1 | Earlier score + fast backend | True | True | 19.85 | 16 | 1 |
| 15 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw000_external | 1 | Earlier score + fast backend | False | False | 15.31 | 24 | 1 |
| 16 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw000_external | 1 | Focused score + fast backend | False | False | 15.45 | 24 | 1 |
| 17 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw090_external | 1 | Focused score + fast backend | True | True | 19.69 | 20 | 2 |
| 18 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw090_external | 1 | Earlier score + fast backend | True | True | 19.49 | 20 | 1 |
| 19 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw090_external | 1 | Earlier score + fast backend | False | False | 25.02 | 16 | 1 |
| 20 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw090_external | 1 | Focused score + fast backend | True | True | 21.95 | 28 | 2 |
| 21 | Hammer / Wooden handle only | 048_hammer_yaw000_external | 1 | Earlier score + fast backend | True | True | 17.45 | 12 | 1 |
| 22 | Hammer / Wooden handle only | 048_hammer_yaw000_external | 1 | Focused score + fast backend | True | True | 17.53 | 12 | 1 |
| 23 | Hammer / Hammer head only | 048_hammer_yaw000_external | 1 | Focused score + fast backend | True | True | 18.03 | 14 | 1 |
| 24 | Hammer / Hammer head only | 048_hammer_yaw000_external | 1 | Earlier score + fast backend | True | True | 19.61 | 16 | 1 |
| 25 | Hammer / Wooden handle only | 048_hammer_yaw090_external | 1 | Focused score + fast backend | True | True | 27.32 | 20 | 2 |
| 27 | Hammer / Hammer head only | 048_hammer_yaw090_external | 1 | Earlier score + fast backend | False | False | 17.65 | 21 | 2 |
| 28 | Hammer / Hammer head only | 048_hammer_yaw090_external | 1 | Focused score + fast backend | True | True | 25.49 | 24 | 1 |
| 29 | Spatula / Handle only | 033_spatula_yaw000_external | 1 | Earlier score + fast backend | False | False | 11.71 | 12 | 1 |
| 30 | Spatula / Handle only | 033_spatula_yaw000_external | 1 | Focused score + fast backend | False | False | 14.42 | 18 | 1 |
| 31 | Spatula / Blade only | 033_spatula_yaw000_external | 1 | Earlier score + fast backend | False | False | 13.46 | 12 | 1 |
| 32 | Spatula / Blade only | 033_spatula_yaw000_external | 1 | Focused score + fast backend | False | False | 13.38 | 12 | 1 |
| 33 | Spatula / Handle and stem | 033_spatula_yaw000_external | 1 | Earlier score + fast backend | False | False | 16.48 | 12 | 1 |
| 34 | Spatula / Handle and stem | 033_spatula_yaw000_external | 1 | Focused score + fast backend | False | False | 15.05 | 12 | 1 |
| 35 | Spatula / Handle only | 033_spatula_yaw090_external | 1 | Focused score + fast backend | False | False | 17.43 | 12 | 1 |
| 36 | Spatula / Handle only | 033_spatula_yaw090_external | 1 | Earlier score + fast backend | True | True | 16.75 | 12 | 1 |
| 37 | Spatula / Blade only | 033_spatula_yaw090_external | 1 | Focused score + fast backend | False | False | 17.96 | 22 | 1 |
| 38 | Spatula / Blade only | 033_spatula_yaw090_external | 1 | Earlier score + fast backend | False | False | 15.92 | 20 | 1 |
| 39 | Spatula / Handle and stem | 033_spatula_yaw090_external | 1 | Earlier score + fast backend | True | True | 16.99 | 12 | 1 |
| 40 | Spatula / Handle and stem | 033_spatula_yaw090_external | 1 | Focused score + fast backend | True | True | 17.30 | 12 | 1 |
| 41 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw000_external | 1 | Focused score + fast backend | False | False | 13.44 | 12 | 1 |
| 42 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw000_external | 1 | Earlier score + fast backend | True | True | 17.19 | 12 | 1 |
| 43 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw000_external | 1 | Focused score + fast backend | False | False | 16.25 | 13 | 1 |
| 44 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw000_external | 1 | Earlier score + fast backend | False | False | 16.94 | 13 | 1 |
| 45 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw000_external | 1 | Earlier score + fast backend | False | False | 14.30 | 13 | 1 |
| 46 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw000_external | 1 | Focused score + fast backend | True | True | 17.34 | 12 | 1 |
| 47 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw090_external | 1 | Earlier score + fast backend | False | False | 15.20 | 14 | 1 |
| 48 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw090_external | 1 | Focused score + fast backend | True | True | 19.34 | 17 | 1 |
| 49 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw090_external | 1 | Focused score + fast backend | True | True | 20.65 | 24 | 1 |
| 50 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw090_external | 1 | Earlier score + fast backend | True | True | 17.32 | 12 | 1 |
| 51 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw090_external | 1 | Focused score + fast backend | True | True | 19.46 | 16 | 1 |
| 52 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw090_external | 1 | Earlier score + fast backend | True | True | 18.62 | 15 | 1 |
| 53 | Bottle / Bottle body only | 006_mustard_bottle_yaw000_external | 1 | Earlier score + fast backend | False | False | 17.10 | 12 | 1 |
| 54 | Bottle / Bottle body only | 006_mustard_bottle_yaw000_external | 1 | Focused score + fast backend | False | False | 23.70 | 20 | 1 |
| 55 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw000_external | 1 | Earlier score + fast backend | True | True | 17.52 | 12 | 1 |
| 56 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw000_external | 1 | Focused score + fast backend | True | True | 15.39 | 16 | 1 |
| 57 | Bottle / Bottle body only | 006_mustard_bottle_yaw090_external | 1 | Focused score + fast backend | False | False | 18.71 | 12 | 1 |
| 58 | Bottle / Bottle body only | 006_mustard_bottle_yaw090_external | 1 | Earlier score + fast backend | True | True | 16.64 | 12 | 1 |
| 59 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw090_external | 1 | Focused score + fast backend | True | True | 15.83 | 12 | 1 |
| 60 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw090_external | 1 | Earlier score + fast backend | True | True | 15.60 | 12 | 1 |
| 61 | Mug / Mug handle only | 025_mug_yaw000_external | 2 | Focused score + fast backend | True | True | 17.42 | 24 | 1 |
| 62 | Mug / Mug handle only | 025_mug_yaw000_external | 2 | Earlier score + fast backend | True | True | 19.98 | 28 | 2 |
| 63 | Mug / Outer wall only | 025_mug_yaw000_external | 2 | Focused score + fast backend | True | False | 19.07 | 24 | 1 |
| 64 | Mug / Outer wall only | 025_mug_yaw000_external | 2 | Earlier score + fast backend | True | False | 17.57 | 21 | 1 |
| 65 | Mug / Outer and inner walls | 025_mug_yaw000_external | 2 | Focused score + fast backend | True | True | 21.46 | 26 | 1 |
| 66 | Mug / Outer and inner walls | 025_mug_yaw000_external | 2 | Earlier score + fast backend | True | True | 20.14 | 24 | 2 |
| 67 | Mug / Mug handle only | 025_mug_yaw090_external | 2 | Earlier score + fast backend | False | False | 17.36 | 32 | 2 |
| 68 | Mug / Mug handle only | 025_mug_yaw090_external | 2 | Focused score + fast backend | False | False | 16.85 | 31 | 2 |
| 69 | Mug / Outer wall only | 025_mug_yaw090_external | 2 | Focused score + fast backend | True | True | 18.50 | 20 | 1 |
| 70 | Mug / Outer wall only | 025_mug_yaw090_external | 2 | Earlier score + fast backend | True | False | 19.56 | 20 | 1 |
| 71 | Mug / Outer and inner walls | 025_mug_yaw090_external | 2 | Focused score + fast backend | True | True | 19.40 | 20 | 1 |
| 72 | Mug / Outer and inner walls | 025_mug_yaw090_external | 2 | Earlier score + fast backend | False | False | 20.98 | 20 | 1 |
| 73 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw000_external | 2 | Earlier score + fast backend | True | True | 17.83 | 14 | 1 |
| 74 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw000_external | 2 | Focused score + fast backend | True | True | 16.00 | 12 | 1 |
| 75 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw000_external | 2 | Earlier score + fast backend | False | False | 15.50 | 24 | 1 |
| 76 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw000_external | 2 | Focused score + fast backend | False | False | 15.22 | 24 | 1 |
| 77 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw090_external | 2 | Focused score + fast backend | True | True | 19.60 | 24 | 1 |
| 78 | Screwdriver / Handle only | 043_phillips_screwdriver_yaw090_external | 2 | Earlier score + fast backend | False | False | 16.36 | 22 | 2 |
| 79 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw090_external | 2 | Focused score + fast backend | True | True | 20.36 | 19 | 2 |
| 80 | Screwdriver / Metal shaft and tip | 043_phillips_screwdriver_yaw090_external | 2 | Earlier score + fast backend | True | True | 22.80 | 28 | 2 |
| 81 | Hammer / Wooden handle only | 048_hammer_yaw000_external | 2 | Earlier score + fast backend | True | True | 17.41 | 12 | 1 |
| 82 | Hammer / Wooden handle only | 048_hammer_yaw000_external | 2 | Focused score + fast backend | True | True | 17.72 | 12 | 1 |
| 83 | Hammer / Hammer head only | 048_hammer_yaw000_external | 2 | Focused score + fast backend | True | True | 20.37 | 13 | 1 |
| 84 | Hammer / Hammer head only | 048_hammer_yaw000_external | 2 | Earlier score + fast backend | True | True | 18.65 | 12 | 1 |
| 85 | Hammer / Wooden handle only | 048_hammer_yaw090_external | 2 | Earlier score + fast backend | True | True | 26.97 | 20 | 2 |
| 86 | Hammer / Wooden handle only | 048_hammer_yaw090_external | 2 | Focused score + fast backend | True | True | 27.14 | 20 | 2 |
| 87 | Hammer / Hammer head only | 048_hammer_yaw090_external | 2 | Earlier score + fast backend | False | False | 19.25 | 21 | 2 |
| 88 | Hammer / Hammer head only | 048_hammer_yaw090_external | 2 | Focused score + fast backend | True | True | 37.03 | 46 | 2 |
| 89 | Spatula / Handle only | 033_spatula_yaw000_external | 2 | Focused score + fast backend | False | False | 13.95 | 12 | 1 |
| 90 | Spatula / Handle only | 033_spatula_yaw000_external | 2 | Earlier score + fast backend | False | False | 16.40 | 12 | 1 |
| 91 | Spatula / Blade only | 033_spatula_yaw000_external | 2 | Focused score + fast backend | False | False | 12.09 | 12 | 1 |
| 92 | Spatula / Blade only | 033_spatula_yaw000_external | 2 | Earlier score + fast backend | False | False | 13.60 | 20 | 1 |
| 93 | Spatula / Handle and stem | 033_spatula_yaw000_external | 2 | Earlier score + fast backend | False | False | 14.01 | 12 | 1 |
| 94 | Spatula / Handle and stem | 033_spatula_yaw000_external | 2 | Focused score + fast backend | False | False | 14.74 | 12 | 1 |
| 95 | Spatula / Handle only | 033_spatula_yaw090_external | 2 | Focused score + fast backend | True | True | 16.77 | 12 | 1 |
| 96 | Spatula / Handle only | 033_spatula_yaw090_external | 2 | Earlier score + fast backend | True | True | 16.58 | 12 | 1 |
| 97 | Spatula / Blade only | 033_spatula_yaw090_external | 2 | Focused score + fast backend | False | False | 19.25 | 24 | 1 |
| 98 | Spatula / Blade only | 033_spatula_yaw090_external | 2 | Earlier score + fast backend | False | False | 18.86 | 28 | 1 |
| 99 | Spatula / Handle and stem | 033_spatula_yaw090_external | 2 | Earlier score + fast backend | True | True | 17.59 | 12 | 1 |
| 100 | Spatula / Handle and stem | 033_spatula_yaw090_external | 2 | Focused score + fast backend | True | True | 17.23 | 12 | 1 |
| 101 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw000_external | 2 | Earlier score + fast backend | True | True | 16.83 | 12 | 1 |
| 102 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw000_external | 2 | Focused score + fast backend | True | True | 17.68 | 15 | 1 |
| 103 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw000_external | 2 | Focused score + fast backend | True | False | 20.94 | 24 | 1 |
| 104 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw000_external | 2 | Earlier score + fast backend | True | True | 20.96 | 24 | 1 |
| 105 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw000_external | 2 | Earlier score + fast backend | False | False | 15.49 | 13 | 1 |
| 106 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw000_external | 2 | Focused score + fast backend | True | True | 17.23 | 12 | 1 |
| 107 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw090_external | 2 | Focused score + fast backend | False | False | 13.38 | 12 | 1 |
| 108 | Wooden spoon / Handle only | polyhaven_wooden_spoon_yaw090_external | 2 | Earlier score + fast backend | True | True | 18.75 | 16 | 1 |
| 109 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw090_external | 2 | Focused score + fast backend | False | False | 21.35 | 24 | 2 |
| 110 | Wooden spoon / Spoon bowl only | polyhaven_wooden_spoon_yaw090_external | 2 | Earlier score + fast backend | False | False | 19.94 | 24 | 2 |
| 111 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw090_external | 2 | Earlier score + fast backend | True | True | 21.07 | 17 | 1 |
| 112 | Wooden spoon / Handle and neck | polyhaven_wooden_spoon_yaw090_external | 2 | Focused score + fast backend | True | True | 18.80 | 16 | 1 |
| 113 | Bottle / Bottle body only | 006_mustard_bottle_yaw000_external | 2 | Focused score + fast backend | True | True | 18.11 | 12 | 1 |
| 114 | Bottle / Bottle body only | 006_mustard_bottle_yaw000_external | 2 | Earlier score + fast backend | True | False | 17.64 | 12 | 1 |
| 115 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw000_external | 2 | Focused score + fast backend | True | True | 15.05 | 12 | 1 |
| 116 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw000_external | 2 | Earlier score + fast backend | True | True | 16.40 | 20 | 1 |
| 117 | Bottle / Bottle body only | 006_mustard_bottle_yaw090_external | 2 | Focused score + fast backend | False | False | 16.21 | 12 | 1 |
| 118 | Bottle / Bottle body only | 006_mustard_bottle_yaw090_external | 2 | Earlier score + fast backend | True | True | 16.86 | 15 | 1 |
| 119 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw090_external | 2 | Focused score + fast backend | True | True | 15.53 | 12 | 1 |
| 120 | Bottle / Cap and nozzle only | 006_mustard_bottle_yaw090_external | 2 | Earlier score + fast backend | True | True | 15.79 | 12 | 1 |

## Interrupted attempts

Interrupted trials count as failures and have no imputed times or contact audits. See corrected denominators below. Time pairing requires completion and part success in both arms.

- Trial 26 (hammer, wooden handle, earlier score) stopped when the camera trajectory exceeded the 10 s timeout. See the original paired_120 log.

## Diagnosis

Focused scoring yielded 36 part successes, 16 incomplete actions, five failures to maintain a lift and three incorrect contacts. The earlier score yielded 33, 19, three and four respectively, plus one interrupted camera motion. All 119 completed runs reached action screening.

All 16 incomplete focused actions coincided with table or screen contact during execution. The evidence does not identify a unique cause. Neither arm logged environmental contact during observation.

Both arms lifted the outer-wall mug in all four attempts. Two focused and one earlier attempt passed the part rule. Submillimetre distance differences near the rim can change the assigned side. Interpret these labels cautiously.

Three follow-up tests were proposed.

1. Calibrate offline mesh contacts on thin objects independently of online candidate refinement.
2. Screen the gripper and arm against observed obstacles. The flat spatula failed all four attempts.
3. Compare the fixed 12-frame window with evidence-based stopping. The average 5.92 s from the first IK candidate to stability also includes sensing and validation.

One of the three additional successes came from the interrupted pair. The advantage on complete pairs was small and varied by object.
