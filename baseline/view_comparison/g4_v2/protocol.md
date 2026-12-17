# Staged evaluation of G4 variants

Four policies ran on 30 layouts with two backend seeds each, giving 60 matched conditions and 240 trajectories. G4 plans the candidate set. Lazy-G4 first ranks endpoints, then plans candidates as needed. The combined variant can switch to a backup. Random-NBV tries candidates in a shuffled order.

Runs alternate within conditions and reverse order on the second seed. The arms share initial state, task, direction and seed. Development checks include 19 historical fast-pass events, which were used for engineering and kept separate from the paired trial counts.

![Task success, clean success and mean duration for four variants](pilot_comparison.png)

## Decision rule

The engineering criteria below determine whether to spend compute on an expanded test. They do not establish statistical equivalence.

1. Lazy-G4 must save at least one second relative to G4 and reduce planning calls.
2. The combined variant must gain at least two clean successes against each G4 variant and lose at most one task success against G4 and random.
3. The combined variant must stay within one second of random on average and actually switch to a backup at least once.

The [decision](pilot_decision.json) was to stop at the pilot. Lazy-G4 cut solved view paths from 2,670 to 124. The combined variant triggered five times and switched once, but its 17 clean successes fell short of the threshold against G4's 19. The [400-case candidate manifest](large_400_candidate_manifest.json) is a plan only.

[Preflight](preflight_summary.json) · [Pilot measurements](pilot_summary.json) · [Decision code](judge_pilot.py) · [New-layout experiment](../lazy_random_200/protocol.md)
