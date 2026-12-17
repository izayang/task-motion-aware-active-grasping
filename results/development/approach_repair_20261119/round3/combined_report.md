# Combined proposals, full-arm ranking and table tolerances

Both arms use table-aware proposals and soft full-arm path scores. Only the table tolerance changes, from 3 mm at the palm and 5 mm at the fingers to zero. Weight stays at 10. Table contact adds no hard rejection. Part and pickup rules remain fixed.
A tip 1 mm below the plane costs about 0.005 in priority. The task can still succeed.

| Setting | Pickup | Compliant pickup | After excluding verified disturbance | Mean over all attempts | Median |
|---|---:|---:|---:|---:|---:|
| Proposal refinement + full-arm cost | 16/22 | 14/22 | 14/22 | 20.88s | 19.96s |
| Combined + surface contact preference | 19/22 | 18/22 | 17/22 | 20.81s | 20.09s |

Review cases with a shift of 10 mm or a rotation of 15° for possible disturbance. These flags do not imply failure. Full physics/part outcomes and continuous displacement remain available.

| ID | Condition/Part | Setting | Compliant pickup | Time | Execution result | Preclosure displacement/Rotation |
|---:|---|---|---|---:|---|---:|
| 1 | 025_mug_yaw000_external / handle | Proposal refinement + full-arm cost | True | 19.95s | succeeded | 0.0 mm / 0.0° |
| 2 | 025_mug_yaw000_external / handle | Combined + surface contact preference | True | 17.62s | succeeded | 0.0 mm / 0.0° |
| 3 | 025_mug_yaw000_external / body | Combined + surface contact preference | True | 19.29s | succeeded | 0.0 mm / 0.0° |
| 4 | 025_mug_yaw000_external / body | Proposal refinement + full-arm cost | True | 22.86s | succeeded | 0.0 mm / 0.0° |
| 5 | 025_mug_yaw000_external / body_inner | Proposal refinement + full-arm cost | True | 18.87s | succeeded | 0.0 mm / 0.0° |
| 6 | 025_mug_yaw000_external / body_inner | Combined + surface contact preference | True | 19.60s | succeeded | 0.0 mm / 0.0° |
| 7 | 025_mug_yaw090_external / handle | Combined + surface contact preference | True | 23.37s | succeeded | 10.1 mm / 17.3° |
| 8 | 025_mug_yaw090_external / handle | Proposal refinement + full-arm cost | False | 23.69s | succeeded | 0.0 mm / 0.0° |
| 9 | 025_mug_yaw090_external / body | Proposal refinement + full-arm cost | True | 18.10s | succeeded | 0.0 mm / 0.0° |
| 10 | 025_mug_yaw090_external / body | Combined + surface contact preference | True | 17.54s | succeeded | 0.0 mm / 0.0° |
| 11 | 025_mug_yaw090_external / body_inner | Combined + surface contact preference | True | 20.57s | succeeded | 0.0 mm / 0.0° |
| 12 | 025_mug_yaw090_external / body_inner | Proposal refinement + full-arm cost | True | 17.71s | succeeded | 0.0 mm / 0.0° |
| 13 | 043_phillips_screwdriver_yaw000_external / handle | Proposal refinement + full-arm cost | True | 19.12s | succeeded | 0.0 mm / 0.0° |
| 14 | 043_phillips_screwdriver_yaw000_external / handle | Combined + surface contact preference | True | 21.28s | succeeded | 0.0 mm / 0.0° |
| 15 | 043_phillips_screwdriver_yaw000_external / metal | Combined + surface contact preference | True | 22.10s | succeeded | 0.0 mm / 0.0° |
| 16 | 043_phillips_screwdriver_yaw000_external / metal | Proposal refinement + full-arm cost | False | 18.94s | retreat_execution_failed | 0.4 mm / 3.7° |
| 17 | 043_phillips_screwdriver_yaw090_external / handle | Proposal refinement + full-arm cost | True | 19.98s | succeeded | 0.0 mm / 0.0° |
| 18 | 043_phillips_screwdriver_yaw090_external / handle | Combined + surface contact preference | True | 19.52s | succeeded | 0.0 mm / 0.0° |
| 19 | 043_phillips_screwdriver_yaw090_external / metal | Combined + surface contact preference | True | 23.57s | succeeded | 0.0 mm / 0.3° |
| 20 | 043_phillips_screwdriver_yaw090_external / metal | Proposal refinement + full-arm cost | True | 21.95s | succeeded | 0.0 mm / 0.2° |
| 21 | polyhaven_wooden_spoon_yaw000_external / handle | Proposal refinement + full-arm cost | False | 20.18s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 22 | polyhaven_wooden_spoon_yaw000_external / handle | Combined + surface contact preference | True | 25.48s | succeeded | 0.0 mm / 0.0° |
| 23 | polyhaven_wooden_spoon_yaw000_external / bowl | Combined + surface contact preference | True | 33.30s | succeeded | 0.0 mm / 0.0° |
| 24 | polyhaven_wooden_spoon_yaw000_external / bowl | Proposal refinement + full-arm cost | True | 30.66s | succeeded | 0.0 mm / 0.0° |
| 25 | polyhaven_wooden_spoon_yaw090_external / handle | Proposal refinement + full-arm cost | True | 23.14s | succeeded | 0.0 mm / 0.0° |
| 26 | polyhaven_wooden_spoon_yaw090_external / handle | Combined + surface contact preference | True | 23.47s | succeeded | 0.0 mm / 0.0° |
| 27 | polyhaven_wooden_spoon_yaw090_external / bowl | Combined + surface contact preference | False | 19.04s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 28 | polyhaven_wooden_spoon_yaw090_external / bowl | Proposal refinement + full-arm cost | False | 25.13s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 29 | 006_mustard_bottle_yaw000_external / body | Proposal refinement + full-arm cost | False | 18.63s | succeeded | 0.1 mm / 0.1° |
| 30 | 006_mustard_bottle_yaw000_external / body | Combined + surface contact preference | False | 21.26s | succeeded | 1.1 mm / 0.6° |
| 31 | 006_mustard_bottle_yaw000_external / cap | Combined + surface contact preference | True | 15.17s | succeeded | 0.1 mm / 0.1° |
| 32 | 006_mustard_bottle_yaw000_external / cap | Proposal refinement + full-arm cost | True | 15.27s | succeeded | 0.0 mm / 0.1° |
| 33 | 006_mustard_bottle_yaw090_external / body | Proposal refinement + full-arm cost | True | 16.91s | succeeded | 0.0 mm / 0.0° |
| 34 | 006_mustard_bottle_yaw090_external / body | Combined + surface contact preference | True | 16.57s | succeeded | 0.0 mm / 0.0° |
| 35 | 006_mustard_bottle_yaw090_external / cap | Combined + surface contact preference | True | 15.34s | succeeded | 0.0 mm / 0.0° |
| 36 | 006_mustard_bottle_yaw090_external / cap | Proposal refinement + full-arm cost | True | 16.36s | succeeded | 0.0 mm / 0.0° |
| 37 | 040_large_marker_yaw000_external / body | Proposal refinement + full-arm cost | False | 27.95s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 38 | 040_large_marker_yaw000_external / body | Combined + surface contact preference | False | 22.71s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 39 | 040_large_marker_yaw000_external / cap | Combined + surface contact preference | True | 27.43s | succeeded | 0.0 mm / 0.0° |
| 40 | 040_large_marker_yaw000_external / cap | Proposal refinement + full-arm cost | False | 22.12s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 41 | 040_large_marker_yaw090_external / body | Proposal refinement + full-arm cost | True | 24.82s | succeeded | 0.0 mm / 0.0° |
| 42 | 040_large_marker_yaw090_external / body | Combined + surface contact preference | True | 17.34s | succeeded | 0.0 mm / 0.0° |
| 43 | 040_large_marker_yaw090_external / cap | Combined + surface contact preference | False | 16.30s | grasp_pose_not_reached | 0.0 mm / 0.0° |
| 44 | 040_large_marker_yaw090_external / cap | Proposal refinement + full-arm cost | False | 16.90s | grasp_pose_not_reached | 0.0 mm / 0.0° |
