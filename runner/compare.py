"""Charts and a Markdown table from runs/sweep/comparison.json.

    uv run python -m runner.compare [runs/sweep]
"""

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

NAMES = {"aircraft": "787 (68 m)", "beam": "Beam (30 m)", "part": "Small part (2.5 m)"}
COLOURS = {"aircraft": "#257de0", "beam": "#f47230", "part": "#00b894"}
INK, DIM = "#191919", "#666666"


def main(folder: Path) -> None:
    rows = json.loads((folder / "comparison.json").read_text())
    lines = ["| Object | Fleet | Sensors | Cost (USD) | Scan time (min) | Coverage 3 mm | Coverage 100 mm | RMS (mm) | Collisions |",
             "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {NAMES[r['object']]} | {r['fleet']} | {r['sensors']} | {r['cost_usd']:,} | {r['scan_min']:.0f} | {r['coverage_3mm']:.1%} "
                     f"| {r['coverage_100mm']:.1%} | {r['rms_mm']:.2f} | {r['collisions']} |")
    (folder / "comparison.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))

    panels = [("scan_min", "coverage_3mm", "Coverage against scan time", "Simulated scan time (min)", "Coverage at 3 mm (%)"),
              ("cost_usd", "coverage_3mm", "Coverage against cost", "Hardware cost (thousand USD)", "Coverage at 3 mm (%)"),
              ("cost_usd", "scan_min", "Scan time against cost", "Hardware cost (thousand USD)", "Simulated scan time (min)")]
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 11, "text.color": INK, "axes.labelcolor": DIM, "xtick.color": DIM, "ytick.color": DIM})
    figure, grid = plt.subplots(1, 3, figsize=(16, 5.4), facecolor="white")
    scale = {"scan_min": 1, "cost_usd": 1e-3, "coverage_3mm": 100}
    for ax, (x, y, title, xlabel, ylabel) in zip(grid, panels):
        for name in NAMES:
            mine = [r for r in rows if r["object"] == name]
            xs, ys = ([r[k] * scale[k] for r in mine] for k in (x, y))
            ax.plot(xs, ys, color=COLOURS[name], lw=2, marker="o", ms=9, mec="white", mew=2, label=NAMES[name], zorder=3)
            for r, a, b in zip(mine, xs, ys):
                ax.annotate(r["fleet"], (a, b), (0, 9), textcoords="offset points", ha="center", color=INK, fontsize=10)
        ax.set_title(title, loc="left", fontsize=13, color=INK, pad=12)
        ax.set_xlabel(xlabel), ax.set_ylabel(ylabel)
        ax.margins(0.1, 0.16)
        ax.grid(color="#e8e8e8", lw=1)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
        if y == "scan_min":
            ax.set_ylim(bottom=0)
    handles, labels = grid[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="lower center", ncol=3, frameon=False)
    figure.tight_layout(rect=(0, 0.07, 1, 1))
    figure.savefig(folder / "comparison.png", dpi=110)
    print(folder / "comparison.png")


if __name__ == "__main__":
    main(Path(sys.argv[1] if len(sys.argv) > 1 else "runs/sweep"))
