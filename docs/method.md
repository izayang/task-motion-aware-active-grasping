# From a part request to a verified lift

Consider the mug in the [recording](media/active-grasping.mp4). Its body occupies much of the first image, but the handle is visible only through a narrow opening. More pixels on the body improve the reconstruction without necessarily revealing where the gripper can close. The policy therefore asks how a new view might change the evidence near a pair of prospective finger contacts.

## Inputs and assumptions

The caller supplies a target region, the allowed part IDs and an optional direction constraint. The simulated wrist sensor provides calibrated RGB-D and ideal labels on **visible** surfaces. The policy accumulates past measurements. Full target geometry and ground-truth poses are available to the renderer and offline auditor. Hidden labels are withheld from the policy.

| Object | Request A | Request B |
| --- | --- | --- |
| Mug | Handle | Body, including rim, base and both walls |
| Mustard bottle | Cap and nozzle | Body |
| Phillips screwdriver | Handle | Metal shaft and tip |
| Wooden spoon | Bowl | Handle, including neck and transition |
| Large marker | Cap | Barrel |

A cap is part of a rigid model. The task is to lift the whole object at that location. The system does not unscrew the bottle, remove the marker cap or infer tasks from language. [Inspect the labels](../README.md#explore-the-contact-regions) or read the [benchmark annotations](../benchmarks/occlusion/annotations/).

## Choosing the next view

1. **Fuse observations.** Integrate depth into a TSDF. Retain target points, their observed labels and environmental samples. Visibility changes with both self-occlusion and the external screens.
2. **Estimate missing evidence.** The geometry policy rewards information about occlusion. The region policy concentrates on the requested label. The focused policy considers likely fingertip positions, with a scale derived from the visible part. This is a proxy for useful information. The middle principal extent limits the influence of long objects.
3. **Plan the motion.** Evaluate feasible wrist poses and estimate travel time along planned trajectories. The registered G4 comparison uses a motion weight of 0.25. A distant viewpoint must justify its cost. The camera can continue sampling along the route.
4. **Stop or move again.** A sufficiently stable, high-quality candidate can trigger execution before the view budget runs out. Rejected approaches provide feedback. Recovery is bounded, so a run can end without closing the fingers.

[Focused score](../src/active_grasp/focused_contact.py) · [Motion cost](../src/active_grasp/motion_cost.py) · [Camera planner](../src/active_grasp/planned_camera.py) · [Policy](../src/active_grasp/part_policy.py)

## Planning a grasp

The default [preset](../cfg/contact_regions/approach_repair.json) uses focused scoring and the observed-obstacle backend. GraspGen proposes poses from observed data. The policy evaluates bilateral evidence, stability and motion feasibility. It can refine a contact, try another arm configuration or reconsider a stable alternative when the preferred route is obstructed. A kinematically reachable endpoint can still have a blocked approach.

The [historical coupled variant](history/view-planning.md) also predicts the cost of reaching a particular future grasp. The default leaves this coupling disabled. Other studies used VGN, alternative stop rules or a final hard clearance test. Read the plan associated with each comparison before attributing a difference to a single component.

## Auditing the outcome

| Measure | Requirement |
| --- | --- |
| Physical pickup | Lift above 2 cm and maintain bilateral contact for the final 30 physics steps at 60 Hz. |
| Task success | Pass the lift, meet each finger's region test and satisfy any registered direction constraint. |
| Clean success | Also pass the study's extra-contact audit, including unintended environmental or non-finger contact where specified. |

The [finger-scale audit](../cfg/contact_regions/evaluation.json) accumulates each finger's normal force over the final 0.5 s. At least half must fall on the requested region or within a half-finger-width neighborhood measured **along the surface**. Following the surface avoids shortcuts across thin walls. This approximates the contact patch. It permits incidental contact and individual-frame variations. The audit runs after execution and cannot supply missing evidence to the controller.

For direction-constrained comparisons, orientation is checked at the registered event, typically the first bilateral contact. Some older development reports use an all-contacts rule or only count physical pickups. Their original definitions stay with their tables.

[Contact implementation](../scripts/part_grasp/contact_success.py) · [Strict metrics](../tools/reporting/strict_metrics.py) · [Results by experiment](../results/README.md)
