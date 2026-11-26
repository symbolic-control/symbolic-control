"""Plot the two experiments in a robot JSON export."""

import argparse
import json
from pathlib import Path


VIA = {"R1": "#00766e", "R2": "#9c4a0d", None: "#575f6c"}
REGION_FILL = {"R1": "#d6ece7", "R2": "#fae5ce", "R3": "#dcebd6", "R4": "#e2e4e8"}


def waypoint(trajectory, regions):
    for x, y, _ in trajectory["states"]:
        for name in ("R1", "R2"):
            r = regions[name]
            if r["x"][0] <= x <= r["x"][1] and r["y"][0] <= y <= r["y"][1]:
                return name
    return None


def draw(data):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle

    if data["schema_version"] != 1 or data["state_columns"] != ["x", "y", "theta"]:
        raise ValueError("Expected a version 1 robot trajectory export.")
    regions = {r["name"]: r for r in data["regions"]}
    series = data["trajectories"]
    seen = {waypoint(run, regions) for run in series}
    figure, panels = plt.subplots(1, 2, figsize=(10.4, 5.4), sharex=True, sharey=True)
    for ax, group in zip(panels, ("examples", "repetitions")):
        runs = [run for run in series if run["group"] == group]
        for name, r in regions.items():
            x0, x1 = r["x"]
            y0, y1 = r["y"]
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0,
                                   facecolor=REGION_FILL[name], edgecolor="#78818b", linewidth=0.85))
            label = "R4 · obstacle" if name == "R4" else name
            if name == "R4":
                ax.text((x0 + x1) / 2, (y0 + y1) / 2, label, ha="center", va="center", color="#4a525b")
            else:
                ax.annotate(label, ((x0 + x1) / 2, y1), xytext=(0, 3),
                            textcoords="offset points", ha="center", va="bottom", fontsize=9)
        many = len(runs) > 8
        starts = set()
        for run in runs:
            xs, ys, _ = zip(*run["states"])
            color = VIA[waypoint(run, regions)]
            ax.plot(xs, ys, color=color, lw=0.9 if many else 1.8, alpha=0.45 if many else 1, zorder=2)
            starts.add((xs[0], ys[0]))
            finished = run["status"] == "accepted"
            ax.plot(xs[-1], ys[-1], marker="o" if finished else "x",
                    markerfacecolor="white", markeredgecolor=color, markersize=3.5 if many else 5, zorder=3)
        for x, y in sorted(starts):
            ax.plot(x, y, marker="D", markersize=5, color="#222e3b", zorder=4)
        heading = "Two example starts" if group == "examples" else f"{len(runs)} runs from (6.8, 9)"
        ax.set_title(heading, loc="left", pad=10, fontsize=13, fontweight="semibold")
        ax.set(xlabel="x", xlim=(data["grid"][0]["lower"], data["grid"][0]["upper"]),
               ylim=(data["grid"][1]["lower"], data["grid"][1]["upper"]), aspect="equal")
        ax.set_axisbelow(True)
        ax.grid(color="#e2e5e9", linewidth=0.55)
        ax.spines[["top", "right"]].set_visible(False)
    panels[0].set_ylabel("y")
    handles = [Line2D([], [], color=VIA[name], label=f"Via {name}" if name else "No waypoint visited")
               for name in ("R1", "R2", None) if name in seen]
    handles.append(Line2D([], [], linestyle="none", marker="D", color="#222e3b", markersize=5, label="Start"))
    if any(r["status"] == "accepted" for r in series):
        handles.append(Line2D([], [], linestyle="none", marker="o", color="#465362", markerfacecolor="white",
                              markersize=5, label="Goal reached"))
    if any(r["status"] != "accepted" for r in series):
        handles.append(Line2D([], [], linestyle="none", marker="x", color="#465362", label="Stopped"))
    figure.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False)
    figure.tight_layout(rect=(0, 0.08, 1, 1))
    return figure


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("json_file", type=Path)
    parser.add_argument("--output", type=Path, help="Save PNG, PDF or SVG. Omit to open a window.")
    args = parser.parse_args()
    if args.output:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with args.json_file.open(encoding="utf-8") as source:
        figure = draw(json.load(source))
    if args.output:
        figure.savefig(args.output, dpi=180, bbox_inches="tight", pad_inches=0.14)
    else:
        plt.show()
    plt.close(figure)


if __name__ == "__main__":
    main()
