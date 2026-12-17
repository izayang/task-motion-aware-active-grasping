# Five grasps under occlusion

[Watch the full recording](active-grasping.mp4) · [Loop the mug-handle close-up](mug-handle.gif) · [Run a new trial](../setup.md)

The 1280 × 720 recording runs for 76.9 seconds. It has no audio. Each sequence shows one simulated task, with its own clock and playback rate. The short README preview plays the last sequence at twice the recording speed.

| Approximate start | Contact request | Occlusion | Screens | What to watch |
| --- | --- | --- | ---: | --- |
| 0:00 | Bottle cap | Light | 3 | How little of the object belongs to the requested region |
| 0:11 | Screwdriver handle | Heavy | 2 | How the long shaft and handle separate in the point cloud |
| 0:23 | Marker cap | Moderate | 2 | How the camera reveals the short end of the marker |
| 0:39 | Spoon bowl | Heavy | 3 | Where a gripper can approach between the screens |
| 0:59 | Mug handle | Light | 2 | How the handle emerges from the side of the mug |

## Reading the display

The wrist image shows the target in red between blue screens. The center view shows the Panda and its camera and gripper paths. The right column separates target points, the fused TSDF surface and the observed obstacle cloud. Teal marks visible samples of the requested part.

The five clips illustrate the workflow. For rates and failures, use the [experiment index](../../results/README.md).

## Earlier recordings

The [GraspGen clips](archive/graspgen_20261118/README.md) cover both successful and failed attempts. Three [paired focused-policy clips](archive/focused_efficiency_20261118/) compare elapsed time side by side. The shorter trial holds its last frame. The English edition preserves frame rate and duration. Each manifest stores both the original and English video hashes.
