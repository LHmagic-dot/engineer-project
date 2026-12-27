"""Read-only snapshots from actual EN1 drives. This module has no command API."""

import json
import time
from bisect import bisect_right
from hashlib import sha256
from math import degrees
from pathlib import Path

DATA = (
    Path(__file__).resolve().parents[1]
    / "validation_link_20261226"
    / "linked_runs.json"
)
DIGEST = "6aa80ce534809d3c64228e88b10e059c861232c4aa3ecbbf1c2c88668f252a8f"
RUNS = {
    "uiglgof40": "40 RPM 前进",
    "uiglgob40": "40 RPM 后退",
    "uirev1": "12 RPM 换向 3 次 A",
    "uirev2": "12 RPM 换向 3 次 B",
    "uidense1": "12 RPM 换向 5 次 A",
    "uidense2": "12 RPM 换向 5 次 B",
    "fast4": "9 RPM 快速换向 A",
    "fast5": "9 RPM 快速换向 B",
}
FG, MUTED, GRID = "#eff8f7", "#a0bbc4", "#25434e"
AQUA, GOLD, LIME, BLUE = "#5ee7df", "#ffbe67", "#b9ef68", "#91bbff"
FONT = "Microsoft YaHei UI"


def samples():
    with DATA.open("rb") as file:
        content = file.read(32768)
    if sha256(content).hexdigest() != DIGEST:
        raise ValueError("联动实测记录与验收版本不一致")
    return json.loads(content)


class LinkedReplay:
    """A cursor measured in host milliseconds, with no interpolation of stops."""

    def __init__(self, overview=False):
        self.records = samples()
        self.index = 0
        self.select(0, overview)

    def select(self, delta, overview=False):
        self.index = (self.index + delta) % len(RUNS)
        self.name = tuple(RUNS)[self.index]
        rows = self.records[self.name]
        self.times = [row[0] for row in rows]
        self.end = self.times[-1]
        self.cursor = self.end if overview else 0
        self.playing = not overview
        self.began = time.monotonic()
        self.values = []
        self.spans = []
        # LR/LF/RF/RR normalized for wheel direction. Angles relative to row 0.
        for row in rows:
            ms, w1, w2, w3, w4, j, k, l, sign = row
            self.values.append(
                ((w1 + w2 + w3 + w4) / 4, degrees(j / 1000), k / 10, l / 10)
            )
            if not self.spans or self.spans[-1][1] != sign:
                self.spans.append((ms, sign))
        self.spans.append((self.end, 0))

    def seek(self, fraction):
        self.cursor = round(max(0.0, min(1.0, fraction)) * self.end)
        self.playing = False

    def toggle(self):
        if self.cursor == self.end:
            self.cursor = 0
        self.playing = not self.playing
        self.began = time.monotonic() - self.cursor / 1000

    def advance(self):
        if self.playing:
            self.cursor = max(
                0, min(self.end, round((time.monotonic() - self.began) * 1000))
            )
            if self.cursor >= self.end:
                self.playing = False
        return (
            "linked",
            self.name,
            self.cursor // 20,
            self.playing,
            self.cursor == self.end,
        )

    def draw(self, header, plot, footer, width):
        for c in (header, plot, footer):
            c.delete("all")

        def label(c, x, y, value, color=FG, size=9, bold=False, anchor="w"):
            c.create_text(
                x,
                y,
                text=value,
                anchor=anchor,
                fill=color,
                font=(FONT, size, "bold" if bold else "normal"),
            )

        def right(c, y, value, color=FG, size=9, bold=False):
            label(c, width - 12, y, value, color, size, bold, "e")

        lo, hi = 75, width - 82

        def px(ms):
            return lo + (hi - lo) * ms / self.end

        pos = bisect_right(self.times, self.cursor) - 1
        row = self.values[pos]
        label(header, 12, 21, "实车联动", FG, 14, True)
        label(
            header,
            110,
            22,
            f"{self.index + 1}/{len(RUNS)}   {RUNS[self.name]}",
            AQUA,
            10,
            True,
        )
        right(header, 22, "回放中" if self.playing else "离线", GOLD, 10, True)
        label(header, 12, 54, "四轮均速  /  三轴相对角度", MUTED, 10)
        right(header, 54, "三轴换向请求" if self.index >= 2 else "三轴同时按下", MUTED)
        label(plot, 10, 14, "JKL 请求", MUTED)
        for (t, sign), (t2, _) in zip(self.spans, self.spans[1:]):
            if not sign:
                continue
            color = AQUA if sign > 0 else GOLD
            plot.create_rectangle(
                px(t),
                6,
                px(t2),
                22,
                fill="#18544e" if sign > 0 else "#67451e",
                outline="",
            )
            label(
                plot,
                (px(t) + px(t2)) / 2,
                13,
                "+" if sign > 0 else "−",
                color,
                10,
                True,
                "center",
            )
        direction = self.records[self.name][pos][-1]
        right(
            plot,
            14,
            {0: "松开", 1: "正向", -1: "反向"}[direction],
            {0: MUTED, 1: AQUA, -1: GOLD}[direction],
        )
        for n in range(5):
            x = lo + (hi - lo) * n / 4
            plot.create_line(x, 26, x, 261, fill=GRID)
        for i, (axis, unit, color) in enumerate(
            (
                ("四轮", "RPM", AQUA),
                ("J 回转", "°", GOLD),
                ("K 升降", "°", LIME),
                ("L 伸缩", "°", BLUE),
            )
        ):
            vals = [v[i] for v in self.values]
            low, high = min(0.0, min(vals)), max(0.0, max(vals))
            bottom = 80 + 59 * i

            def py(val, bottom=bottom, low=low, high=high):
                return bottom - 43 * (val - low) / max(0.01, high - low)

            plot.create_line(lo, py(0), hi, py(0), fill="#52717b", dash=(3, 3))
            label(plot, 10, bottom - 22, axis, FG, 10, True)
            if i == 0:
                label(plot, 11, bottom - 2, "RPM", MUTED, 8)
            right(
                plot,
                bottom - 22,
                f"{row[i]:+.2f}" + ("°" if unit == "°" else ""),
                color,
                10,
                True,
            )
            points = [px(0), py(vals[0])]
            prev = vals[0]
            for ms, value in zip(self.times[1:], vals[1:]):
                if value != prev:
                    points.extend((px(ms), py(prev), px(ms), py(value)))
                    prev = value
            points.extend((hi, py(prev)))
            plot.create_line(*points, fill=color, width=1.6)
            x, y = px(self.cursor), py(row[i])
            plot.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline="")
        plot.create_line(
            px(self.cursor), 25, px(self.cursor), 264, fill=FG, dash=(2, 3)
        )
        label(footer, 12, 11, "电机反馈 · 各行独立刻度", MUTED)
        right(footer, 11, f"{self.cursor / 1000:.2f} / {self.end / 1000:.2f} s", FG)
        x = 12 + (width - 24) * self.cursor / self.end
        footer.create_line(12, 27, width - 12, 27, fill=GRID, width=3)
        footer.create_line(12, 27, x, 27, fill=AQUA, width=3)
        footer.create_oval(x - 4, 23, x + 4, 31, fill=AQUA, outline="")
