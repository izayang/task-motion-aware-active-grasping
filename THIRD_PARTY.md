# Sources and attribution

This is a student course project extending existing research software. Removing old Git remotes does not remove attribution, license obligations, or upstream Git history.

| Component | Source | Use in this project |
|---|---|---|
| ActiveGrasp | [ethz-asl/active_grasp](https://github.com/ethz-asl/active_grasp), base commit `f48c5e76f16951f92881fa23b4fa94867afaf664` | Original ROS package, continuous perception, TSDF, NBV and grasping pipeline. MIT notice retained in `LICENSE`. |
| VGN | [ethz-asl/vgn](https://github.com/ethz-asl/vgn) | Original volumetric grasp backend and comparison backend. |
| GraspGen | [NVlabs/GraspGen](https://github.com/NVlabs/GraspGen) | Official pretrained generator/discriminator and later GraspMoE proposals; locally patched optional imports only. Separate dependency, not relicensed as this project. |
| robot_helpers | [mbreyer/robot_helpers](https://github.com/mbreyer/robot_helpers) | ROS, geometry, camera and Bullet utilities. |
| MoveIt / TRAC-IK | [MoveIt](https://github.com/moveit/moveit), [TRAC-IK](https://github.com/ros-industrial-consortium/trac_ik) | Planning and IK through the existing ROS environment. |
| YCB objects | [YCB data](https://ycb-benchmarks.s3.amazonaws.com/index.html) | Mug, screwdriver, bottle and marker in the active set; hammer/spatula retained only as historical assets. Locally added region annotations and simulation collision meshes. |
| Poly Haven wooden spoon | [Asset page](https://polyhaven.com/a/wooden_spoon) | Replacement spoon by Ronnie Barter; CC0. |

Object attribution and exact download hashes are in [data/contact_regions/ATTRIBUTION.txt](data/contact_regions/ATTRIBUTION.txt) and [sources.json](data/contact_regions/sources.json). Model derivatives and annotations do not imply calibrated real-world masses or contact geometry.

Dependency revisions are recorded in [third_party/dependencies.json](third_party/dependencies.json). The selected runtime sources are vendored with original notices; they are not relicensed under the root MIT license. Large neural weights use pinned upstream download URLs with size and SHA-256 verification; see environment/release_assets.json. GPU dependencies are version-pinned in environment text files and installed from package indexes. The root license applies to the ActiveGrasp-derived project, not automatically to third-party code or models. GraspGen is licensed for non-commercial research/evaluation; its license is retained in full. The upstream robot_helpers package has no explicit license file and leaves its license field unspecified; its provenance is preserved without asserting a new license.

The base paper is [Closed-Loop Next-Best-View Planning for Target-Driven Grasping](https://arxiv.org/abs/2207.10543) (IROS 2022). The new task-part experiments and their results belong to this course project and are not the original paper's benchmark results.
