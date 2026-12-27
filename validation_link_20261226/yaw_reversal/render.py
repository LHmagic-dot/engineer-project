"""Draw the comparison only from measured excursions and offline results."""

import csv
import json
import os
import tempfile
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parent
INK, MUTED, GRID = "#163243", "#526b77", "#dbe5e9"
TEAL, GREY, GOLD = "#007a70", "#62798c", "#aa501c"


def render(report, output):
    with (ROOT.parent / "excursions.csv").open(encoding="utf-8-sig") as stream:
        observed = [
            float(row["excursion_mrad"])
            for row in csv.DictReader(stream)
            if row["run"] in ("uidense1", "uidense2")
            and row["axis"] == "J"
            and 2 <= int(row["leg"]) <= 5
        ]

    def middle(field):
        return [
            val
            for run in ("uidense1", "uidense2")
            for val in report["history"][run][field][1:-1]
        ]

    before, after = middle("reference_mrad"), middle("candidate_mrad")
    assert len(observed) == len(before) == len(after) == 8
    fig = plt.figure(figsize=(12.3, 8.8), facecolor="white")

    def text(x, y, content, color=INK, size=11, *, bold=False, align="left"):
        fig.text(
            x,
            y,
            content,
            ha=align,
            va="center",
            fontsize=size,
            weight="bold" if bold else "normal",
            color=color,
        )

    def axes(y, h, top, marks):
        ax = fig.add_axes([0.083, y, 0.866, h])
        ax.set_ylim(0, top)
        ax.set_yticks(marks)
        ax.spines[:].set_visible(False)
        ax.grid(axis="y", color=GRID, lw=0.8, zorder=0)
        ax.set_axisbelow(True)
        ax.tick_params(axis="both", length=0, colors=MUTED, pad=7, labelsize=10)
        ax.set_ylabel("摆幅  /  mrad", color=MUTED, labelpad=12, fontsize=10)
        ax.axhline(8, color=GOLD, ls=(0, (5, 4)), lw=1.1, alpha=0.86)
        return ax

    text(0.048, 0.949, "快速换向时，回转轴能摆多远？", size=21, bold=True)
    text(0.949, 0.950, "EN1   /   离线仿真", TEAL, 12, bold=True, align="right")
    text(
        0.049,
        0.895,
        f"按住约 0.55 秒的 8 次反向，模拟摆幅中位数从 {median(before):.2f} 增至 {median(after):.2f} mrad。"
        "  新版尚未上车。",
        MUTED,
        12,
    )
    text(0.05, 0.827, "01    两段历史按键时序", bold=True, size=13)
    ax = axes(0.554, 0.235, 21, [0, 4, 8, 12, 16, 20])
    ax.set_xlim(0.51, 8.49)
    ax.axvspan(4.5, 8.49, color="#f2f7f9", zorder=-1)
    ax.axvline(4.5, color=GRID, lw=1)
    for x, v, w in zip(range(1, 9), before, after):
        ax.plot([x, x], [v, w], color="#aecacb", lw=2.3, zorder=1)
        ax.text(
            x, w + 1.1, f"{w:.1f}", color=TEAL, fontsize=10, ha="center", weight="bold"
        )
    x = list(range(1, 9))
    ax.scatter(x, after, s=56, color=TEAL, label="新版模拟", zorder=4)
    ax.scatter(
        x,
        before,
        s=44,
        color="white",
        edgecolor=GREY,
        lw=1.9,
        label="旧版模拟",
        zorder=3,
    )
    ax.scatter(
        [i - 0.105 for i in x],
        observed,
        s=37,
        marker="x",
        color=GOLD,
        lw=1.75,
        label="旧版编码器记录",
        zorder=4,
    )
    ax.set_xticks(x, ["正向起步  1", "2", "3", "4", "反向起步  1", "2", "3", "4"])
    ax.legend(
        loc="lower right",
        bbox_to_anchor=(1.01, 1.046),
        ncols=3,
        frameon=False,
        fontsize=10,
        handletextpad=0.3,
        columnspacing=1.1,
        borderpad=0,
    )
    text(0.05, 0.462, "02    每次按住多久，直接影响摆幅", bold=True, size=13)
    ax = axes(0.178, 0.244, 32, [0, 8, 16, 24, 32])
    q = [i for i in report["regular"] if i["neutral"] == 75]
    for name, title, col in (("j", "新版模拟", TEAL), ("reference", "旧版模拟", GREY)):
        holds = [i["hold"] for i in q]
        travel = [i[name]["median"] for i in q]
        ax.plot(
            holds,
            travel,
            lw=2.3,
            color=col,
            marker="o",
            markersize=5,
            markerfacecolor=col if name == "j" else "white",
            markeredgewidth=1.35,
            clip_on=False,
            label=title,
        )
    for item in q:
        t, val = item["hold"], item["j"]["median"]
        if t in (350, 450, 550):
            ax.text(
                t,
                val + (4.8 if t == 350 else 2),
                f"{val:.1f}",
                color=TEAL,
                fontsize=10,
                ha="center",
                weight="bold",
            )
    ax.set_xlim(307, 762)
    ax.set_xticks([320, 350, 400, 450, 500, 550, 625, 750])
    ax.text(751, 8.98, "严格判据  8 mrad", color=GOLD, fontsize=10, ha="right")
    ax.legend(
        loc="lower right",
        bbox_to_anchor=(1.01, 1.043),
        ncols=2,
        frameon=False,
        fontsize=10,
        borderpad=0,
    )
    text(
        0.515,
        0.11,
        "每次按住时间  /  ms    ·    松键间隔 75 ms，每点取 16 次换向的中位数",
        MUTED,
        10,
        align="center",
    )
    text(
        0.05,
        0.049,
        "模型含回转制动段。8 mrad 约合 0.46°，是换向幅度判据。实车摆幅、负载和末端位置需另行测量。",
        MUTED,
        10,
    )
    fig.savefig(output, dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(dir=ROOT) as scratch:
        os.environ["MPLCONFIGDIR"] = scratch
        os.environ["MPLBACKEND"] = "Agg"
        import matplotlib.pyplot as plt
        from matplotlib.font_manager import fontManager

        for file in ("msyh.ttc", "msyhbd.ttc"):
            fontManager.addfont(Path(os.environ["WINDIR"]) / "Fonts" / file)
        plt.rcParams.update({"font.family": "Microsoft YaHei", "text.color": INK})
        render(
            json.loads((ROOT / "metrics.json").read_text("utf8")),
            ROOT / "回转换向对比.png",
        )
