"""Render the paired Breyer/G4 system comparison for the course slides."""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    here = Path(__file__).resolve().parent
    summary = here.parent / "results/strict_main_20261127/final_summary.json"
    data = json.loads(summary.read_text())
    metrics = ["physical", "task_success", "clean_task_success"]
    labels = ["Stable pickup", "Task success", "Clean task success"]
    arms = [("G1", "Breyer et al. (IROS 2022)", "#667788"),
            ("G4", "Ours (G4)", "#147B72")]
    plt.rcParams.update({"font.family": ["DejaVu Sans"],
                         "axes.unicode_minus": False})
    fig, ax = plt.subplots(figsize=(10.2, 5.4))
    fig.subplots_adjust(left=.20, right=.92, top=.78, bottom=.23)
    for arm, (key, name, color) in enumerate(arms):
        row = data["arms"][key]
        n = row["attempts"]
        counts = [row[m] for m in metrics]
        rates = [100 * count / n for count in counts]
        positions = [i + (arm - .5) * .32 for i in range(len(metrics))]
        ax.barh(positions, rates, height=.27, color=color, label=name)
        for pos, rate, count in zip(positions, rates, counts):
            ax.text(rate + 1, pos, f"{rate:.1f}%  ({count}/{n})", va="center", fontsize=10)
    ax.set(yticks=range(len(labels)), yticklabels=labels, xlim=(0, 100),
           xlabel="All attempts (%)")
    ax.invert_yaxis()
    ax.grid(axis="x", color="#DEE3E3", linewidth=.8)
    ax.set_axisbelow(True)
    ax.spines[["left", "right", "top"]].set_visible(False)
    ax.tick_params(axis="y", length=0, pad=8, labelsize=12)
    ax.legend(loc="lower right", bbox_to_anchor=(1, 1.01), ncol=2, frameon=False)
    fig.text(.06, .91, "Grasping under occlusion", fontsize=21, fontweight="bold")
    pair = data["pairs"]["G4-G1/task_success"]
    lo, hi = pair["ci95"]
    fig.text(.06, .11, f"Paired task success difference  {100*pair['delta']:+.1f} pp"
             f"    ·    95% Layout-paired interval  [{100*lo:+.1f}, {100*hi:+.1f}]")
    fig.text(.06, .052, "2026-11-27 30 layouts × 2 seeds · System comparison with different task inputs, grasp generators and execution policies",
             fontsize=9, color="#47545D")
    fig.savefig(here / "breyer_vs_ours.png", dpi=220)
    plt.close(fig)


if __name__ == "__main__":
    main()
