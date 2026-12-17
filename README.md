<h1 align="center">Task- and Motion-Aware Active Grasping<br>under Occlusion</h1>

<p align="center">
  <b>Where should a robot look next if it has to pick up a mug by its handle?</b>
</p>

<p align="center">
  <a href="docs/media/active-grasping.mp4"><b>Watch all five tasks (1:17)</b></a> &nbsp;·&nbsp;
  <a href="#quick-start">Quick start</a> &nbsp;·&nbsp;
  <a href="#how-it-works">Method</a> &nbsp;·&nbsp;
  <a href="#results">Results</a> &nbsp;·&nbsp;
  <a href="docs/README.md">Documentation</a>
</p>

<p align="center">
  <a href="docs/media/active-grasping.mp4"><img src="docs/media/mug-handle.gif" width="896" alt="A simulated Franka Panda moves its wrist camera around two screens, reconstructs the mug handle, grasps it and lifts the mug."></a>
  <br>
  <sub>Mug handle · Two occluders · Preview at 2× the video speed. Teal marks the requested part as it comes into view.</sub>
</p>

A grasp on the rim can lift the mug and still fail the task. Our simulated Franka Panda moves a wrist-mounted RGB-D camera to find evidence for **where both fingers can land**. It weighs that evidence against the time needed to move the arm, then plans and checks the approach.

The [full recording](docs/media/active-grasping.mp4) follows five grasps in order — **bottle cap, screwdriver handle, marker cap, spoon bowl and mug handle**. The [demo guide](docs/media/README.md) explains the camera, surface reconstruction and motion overlays.

## Quick start

### Explore the contact regions

Clone the repository and open the interactive 3D viewer with Python 3 and a browser. This path needs no robot software or GPU inference.

```bash
git clone https://github.com/izayang/task-motion-aware-active-grasping.git
cd task-motion-aware-active-grasping
python3 -m http.server 8766 --bind 127.0.0.1 --directory data/contact_regions/review
```

Open [localhost:8766](http://127.0.0.1:8766/). Select the mug, switch between **handle** and **body**, and rotate the mesh to inspect the boundary. Stop the server with Ctrl+C.

### Run a simulated grasp

On Linux x86-64 with Conda, an NVIDIA driver compatible with CUDA 12.8, a display and the [build prerequisites](docs/setup.md), run these commands from the repository root.

```bash
python3 tools/install_release_assets.py
bash tools/setup_envs.sh
bash scripts/part_grasp/demo_approach_repair.sh
```

The launcher runs one mug-handle trial, audits the motion and renders a replay under `outputs/approach_repair_demo_<timestamp>/`. See the [installation guide](docs/setup.md) for existing environments and the [benchmark instructions](benchmarks/occlusion/README.md) for batch runs.

## How it works

1. **Observe.** Fuse incoming depth frames into a truncated signed distance field (TSDF). Keep the visible target points, their part labels and the observed obstacles separate.
2. **Choose a view.** Score reachable wrist poses for evidence about the requested contacts. Account for the planned trajectory time, then update the reconstruction as the arm moves.
3. **Grasp.** Generate poses with GraspGen, check contact placement and approach feasibility, and try alternatives within a fixed budget if the first approach is blocked.
4. **Verify.** After the lift, use simulator contact forces to check each finger against the requested region. Record unintended contact separately.

[Method and assumptions](docs/method.md) · [View scoring](src/active_grasp/focused_contact.py) · [Execution settings](cfg/contact_regions/approach_repair.json) · [Contact audit](scripts/part_grasp/contact_success.py)

## Results

### Does moving the camera help?

With the same grasp backend, the contact-aware policy completed **44 of 60** tasks. Repeated observations from a stationary wrist completed **22 of 60**. Across 30 layouts and two seeds per layout, moving the camera gained 24 successes and lost two, at an average cost of 73 cm of additional camera travel.

[![Task success and average wrist travel for six policies on the same 60 trials](baseline/view_comparison/final.png)](baseline/view_comparison/README.md)

The choice of active policy matters less in these trials. Geometry alone reached 43/60. In a [separate test on 200 new layouts](baseline/view_comparison/lazy_random_200/report.md), both Lazy-G4 and random reachable views completed 145/200 tasks.

### Does the gripper hold the requested part?

The [400-scene benchmark](benchmarks/occlusion/README.md) covers five objects, ten part requests and three occlusion levels. The following four policies share the same execution backend in the [audited experiment](results/nightly2000_20261129/README.md).

| View policy | Physical pickup | Task success | Mean time on task successes |
| --- | ---: | ---: | ---: |
| Geometry | 327/400 | 325/400 (81.25%) | 18.50 s |
| Focused contact | 325/400 | 323/400 (80.75%) | 17.88 s |
| Part region | 323/400 | 316/400 (79.00%) | 17.84 s |
| Value of information | 317/400 | 315/400 (78.75%) | 17.60 s |

Task success requires a stable lift, the requested contacts and any specified approach direction. Incidental collisions are counted separately. The simulator supplies calibrated sensing, a target region and ideal labels for visible surfaces. These are simulation results on development scenes.

The [default configuration](cfg/contact_regions/approach_repair.json) uses a different backend. Its [earlier evaluation](results/github_views_new_backend400_20261126/README.md) recorded **321/400 physical pickups**. The [results index](results/README.md) separates the protocols and links to the trial data.

## Repository guide

| Directory | Contents |
| --- | --- |
| [src/active_grasp](src/active_grasp/) | View selection, motion planning, grasp generation and control |
| [scripts/part_grasp](scripts/part_grasp/) · [tools](tools/) | Experiment launchers, environment setup, asset preparation and reporting |
| [cfg](cfg/) · [data](data/contact_regions/) · [assets](assets/) | Runtime settings, contact labels, meshes and robot models |
| [benchmarks](benchmarks/occlusion/) · [baseline](baseline/README.md) | Saved scenes, matched comparisons and external methods |
| [tests](tests/) · [results](results/README.md) | Regression tests, published measurements and verification |
| [docs](docs/README.md) | Demo, setup, technical notes and project history |

## Credits and licensing

**ME4670J · Team 9 · Shanghai Jiao Tong University**

This course project extends [ActiveGrasp](https://github.com/ethz-asl/active_grasp) (IROS 2022) with part-specific tasks, motion-aware observation and contact auditing. It retains the upstream ROS package name and [MIT notice](LICENSE). [GraspGen](https://github.com/NVlabs/GraspGen), [VGN](https://github.com/ethz-asl/vgn), model weights and meshes have their own terms. See [third-party sources and restrictions](THIRD_PARTY.md) before reuse.
