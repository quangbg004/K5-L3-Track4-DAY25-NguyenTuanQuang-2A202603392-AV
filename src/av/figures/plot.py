"""Draw the AV delay sweep from its CSV. Install matplotlib before running."""

import csv
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.ticker import FuncFormatter, NullFormatter


FIGURES = Path(__file__).resolve().parent
SERIES = {
    ("pure_pursuit", False): ("Pure Pursuit", "#1a518a", "o", "-"),
    ("stanley", False): ("Stanley", "#b35420", "s", "--"),
    ("mpc", False): ("MPC", "#6b5198", "^", "-."),
    ("mpc", True): ("MPC bù trễ", "#16756c", "D", ":"),
}


def comma(value, _):
    return f"{value:g}".replace(".", ",")


def main():
    with (FIGURES.parent / "results" / "delay_sweep.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    speeds = sorted({float(row["v_set"]) for row in rows})
    delays = sorted({float(row["delay"]) for row in rows})
    fig = Figure(figsize=(11.5, 4.8), facecolor="#ffffff")
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, len(speeds), sharey=True, squeeze=False)[0]

    for speed, ax in zip(speeds, axes):
        for (kind, compensate), (_, color, marker, line) in SERIES.items():
            series = sorted(
                (row for row in rows if float(row["v_set"]) == speed and row["kind"] == kind
                 and (float(row["comp_delay"] or 0) > 0) == compensate),
                key=lambda row: float(row["delay"]),
            )
            if not series:
                continue
            x = [float(row["delay"]) for row in series]
            y = [float(row["cte_rms"]) for row in series]
            reached = [i for i, row in enumerate(series) if row["completed"] == "1"]
            failed = [i for i, row in enumerate(series) if row["completed"] == "0"]
            ax.plot(x, y, color=color, linestyle=line, marker=marker, markevery=reached,
                    linewidth=1.7, markersize=5.5)
            ax.scatter([x[i] for i in failed], [y[i] for i in failed], color=color,
                       marker="x", s=45, linewidths=1.6, zorder=4)

        ax.set_title(f"{speed:g} m/s", loc="left", fontsize=12, fontweight="bold", pad=8)
        ax.set_xticks(delays, labels=[comma(delay, None) for delay in delays])
        ax.set_yscale("log")
        ax.set_yticks([0.02, 0.05, 0.1, 0.2, 0.5])
        ax.yaxis.set_major_formatter(FuncFormatter(comma))
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.grid(axis="y", which="major", color="#dce1e6", linewidth=0.7)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["left", "bottom"]].set_color("#9aa3ad")
        ax.tick_params(axis="both", colors="#334155", labelsize=9)

    axes[0].set_ylabel("CTE RMS (m, thang log)")
    fig.subplots_adjust(left=0.09, right=0.98, top=0.73, bottom=0.26, wspace=0.14)
    fig.text(0.09, 0.93, "Sai số bám làn theo độ trễ actuator", fontsize=18,
             fontweight="bold", color="#162437")
    fig.text(0.09, 0.86, "Thí nghiệm A · đường trống", fontsize=11,
             color="#475569")
    fig.supxlabel("Độ trễ actuator (s)", y=0.15, fontsize=11)
    handles = [Line2D([0], [0], color=color, marker=marker, linestyle=line, label=label)
               for label, color, marker, line in SERIES.values()]
    handles.append(Line2D([0], [0], color="#334155", marker="x", linestyle="none", label="Không hoàn thành"))
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.025),
               ncols=len(handles), frameon=False, fontsize=10)
    fig.savefig(FIGURES / "cte_theo_tre.png", dpi=145)


if __name__ == "__main__":
    main()
