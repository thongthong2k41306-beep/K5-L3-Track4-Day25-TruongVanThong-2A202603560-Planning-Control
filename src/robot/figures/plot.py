"""Draw the Experiment B comparison from phase.csv (requires matplotlib)."""

import csv
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap


def main():
    figure_dir = Path(__file__).resolve().parent
    csv_path = figure_dir.parent / "results" / "phase.csv"
    with csv_path.open(encoding="utf-8", newline="") as handle:
        rows = [row for row in csv.DictReader(handle) if row["split"] == "tuning"]

    paths = {"centerline": "Bám tâm hành lang", "astar": "Bám đường A*"}
    widths = sorted({float(row["width"]) for row in rows})
    lookaheads = sorted({float(row["lookahead"]) for row in rows})
    seeds = {row["seed"] for row in rows}
    speeds = {float(row["v_ref"]) for row in rows}
    total = len(seeds)
    counts = Counter()
    successes = Counter()
    for row in rows:
        key = (row["path_source"], float(row["width"]), float(row["lookahead"]))
        counts[key] += 1
        successes[key] += int(row["success"])
    if not counts or len(speeds) != 1 or any(
        counts[path, width, lookahead] != total
        for path in paths for width in widths for lookahead in lookaheads
    ):
        raise ValueError("Run 'run_all.py phase --astar' to generate both complete tuning grids.")

    def decimal(number):
        return f"{number:.1f}".replace(".", ",")

    colors = ListedColormap(plt.get_cmap("PuBu")([i / total for i in range(total + 1)]))
    scale = BoundaryNorm([i - 0.5 for i in range(total + 2)], colors.N)
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3), sharey=True, layout="constrained")
    for ax, (path, title) in zip(axes, paths.items()):
        grid = [[successes[path, width, lookahead] for lookahead in lookaheads] for width in widths]
        heatmap = ax.imshow(grid, origin="lower", cmap=colors, norm=scale, interpolation="nearest")
        ax.set_title(title, loc="left", pad=10, fontweight="bold")
        ax.set_xticks(range(len(lookaheads)), [decimal(value) for value in lookaheads])
        ax.set_yticks(range(len(widths)), [decimal(value) for value in widths])
        ax.set_xlabel("Khoảng nhìn trước (m)")
        for i, row in enumerate(grid):
            for j, success in enumerate(row):
                color = "white" if success >= 0.7 * total else "#13283d"
                ax.text(j, i, f"{success}/{total}", color=color, ha="center", va="center")

    axes[0].set_ylabel("Bề rộng hành lang (m)")
    fig.suptitle(f"TN B · {total} seed tuning · Tốc độ tham chiếu {decimal(speeds.pop())} m/s",
                 fontsize=15, fontweight="bold")
    legend = fig.colorbar(heatmap, ax=axes, ticks=range(total + 1), shrink=0.85, pad=0.03)
    legend.set_label(f"Số lượt tới đích trên {total}")
    fig.savefig(figure_dir / "phase_comparison.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
