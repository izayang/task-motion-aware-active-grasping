# How to compare grasping systems

## Three questions need different controls

**Can the robot follow a part request?** Measure stable pickup and audit the contacts separately. For a handle task, lifting the mug by its body is a physical success and a task failure. A full-system comparison can change sensing, the generator and execution together.

**What did the camera choice contribute?** Keep the backend, feasible views, labels, stopping rule, start state and seed fixed. Repeated images at a stationary wrist control for the frame history needed to trigger a grasp. An early-stop route and a full route separate the cost of additional motion from the value of another image.

**Is it worth planning every candidate?** Compare against a reachable random policy under identical limits. Charge both successful and failed attempts. Record candidate planning separately from executing the chosen camera motion. The [matched random comparison](../../baseline/view_comparison/batch3/README.md) led to a [lazy-planning follow-up](../../baseline/view_comparison/lazy_random_200/protocol.md).

## Related approaches considered during development

| Approach | Interface relevant to this project | Comparison boundary |
| --- | --- | --- |
| [ActiveGrasp](https://github.com/ethz-asl/active_grasp) | Continuous reconstruction and geometry-driven camera motion | A whole-object policy can be evaluated offline for part success. It does not receive the same request. |
| [GCNGrasp-VP](https://github.com/Instinct323/GCNGrasp-VP) | View selection from visible points, class and verb | Compare [aligned verbs and requested parts](../../baseline/observation_preflight.md) on a shared grasp backend. |
| [Contact-GraspNet](https://github.com/NVlabs/contact_graspnet) | Contact-anchored proposals and local point-cloud filtering | Candidate filtering alone leaves view planning and execution untested. |
| [ThinkGrasp](https://h-freax.github.io/thinkgrasp_page/) · [GraspMolmo](https://abhaybd.github.io/GraspMolmo/) · [AffordGrasp](https://eqcy.github.io/affordgrasp/) | Inferring a task region from language or visual context | Our simulator supplies visible part labels. Separate region prediction from pickup and contact accuracy. |
| [ActiveNGF](https://github.com/mahaoxiang822/ActiveNGF) | View selection from disagreement between grasp predictions | Feasible grasp information and evidence about a specific contact can favor different camera poses. |

The project uses pretrained networks. Published results on different assets, annotation sources, execution checks or robots cannot be pooled into a common leaderboard. The [baseline index](../../baseline/README.md) identifies which implementations actually ran.

## Evidence retained in the repository

The [film](../media/README.md) shows observed targets, a fused surface and measured obstacles. Its external camera is a replay aid. The policy sees wrist observations. The archived side-by-side clips synchronize at reset or by task time as indicated in each manifest. A short clip can hold its final frame while its partner finishes.

The original studies distinguished search and execution, successful-only means, all-attempt means and matched-success means. Keep those denominators with any quoted time. The [results index](../../results/README.md) connects each comparison to its own plans and outcome files. Frame-level reanalysis still needs the recording machine's source data.
