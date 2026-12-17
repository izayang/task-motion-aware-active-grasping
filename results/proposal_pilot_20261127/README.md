# Six-layout feasibility pilot

[Trial data](trials.json) · [Summary](summary.json) · [Terminal contact windows](terminal_windows.zip) · [Spoon diagnostics](spoon_diagnostics/)

Seven policies ran on six matched layouts. In this chart, both teal categories pass the part task. The lighter shade marks additional contact with the environment or a non-finger link touching the target.

![Paired outcomes by policy and layout](paired_outcomes.png)

## What the pilot showed

Focused scoring and the final 6 cm approach check each completed the same three tasks. With the check enabled, all three succeeded without additional contact. The unchecked runs touched two screens and one table. Average time across all attempts rose from 30.11 to 31.47 s.

The check rejected four of 18 candidate paths. On mug 219 a backup succeeded after the first rejection. Spoon 352 lost three paths and never lifted. Only the mug provides direct evidence that rejection changed a successful choice. Repeat runs on the spoon varied even with a fixed seed.

At motion weight 0.25, focused scoring completed three tasks and geometry completed one. Removing the motion penalty gave three and two respectively. For focused scoring, the weight reduced mean camera travel from 1.325 to 1.098 m and mean duration from 31.69 to 30.11 s. Upstream ActiveGrasp lifted two mugs with no handle force on either finger.

## Two distinct failure modes

- Mug 191 first exposed the handle at 4.74 s. The highest compatible quality was 0.488, below the 0.8 threshold.
- Spoon bowls 352 and 366 were visible immediately and reached quality 0.963 and 0.964. Neither reached execution. On 352, geometry blocked five checks and planning failed once. On 366 the logs also show an incomplete lift and an exhausted pregrasp budget.

The pilot motivated the [larger comparison](../strict_main_20261127/README.md). The [earlier 400-scene analysis](published_400.json) is a separate retrospective calculation.
