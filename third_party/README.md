# Vendored runtime dependencies

The exact source revisions used by the selected version are included here so the project does not require an old local workspace. See [dependencies.json](dependencies.json) for commits and local compatibility changes.

- `GraspGen/`: generator/discriminator and GraspMoE proposal code, commit `2dd8852e1be60f5f9d277fafcc621835cdf59110`. The optional-import patch is already applied; do not apply it again. NVIDIA research/evaluation license and asset notices retained.
- `vgn/`: original volumetric backend; its small `vgn_conv.pth` is included.
- `robot_helpers/`: original utilities with the same MoveIt compatibility patch used in experiments. Upstream package leaves the license field unspecified; no new license is asserted for these files.
- `trac_ik/`: IK library and Python bindings.
- `franka_gripper/`: message interfaces with the existing simulation-only CMake option; original source notices retained.

`GraspGenX/` is an unused local research checkout and is ignored; it is not part of the selected method. Build artifacts and nested `.git` metadata are excluded. See [setup.md](../docs/setup.md) for environment setup. No dependency is silently relabeled as original student code or relicensed under the root MIT notice.
