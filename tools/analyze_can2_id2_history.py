"""Read-only longitudinal forensic analyzer for CAN1 wheel voltages (ID1-ID4) and CAN2 telemetry."""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import statistics
import sys

RE_WHEEL_VBUS = re.compile(r"T00000([1-4])00424([0-9A-F]{4})6B")
RE_UL = re.compile(r"UL,[^\r\n\"']*esr=([0-9A-F]{8})")
RE_UO = re.compile(r"UO,[0-9A-F]{4},(\d+),(\d+),(\d+),(\d+),(\d+),(-?\d+),(\d+),(\d+),(\d+),(\d+),(-?\d+),(\d+)")


def analyze_file(path: Path) -> dict:
    """Scan a single events.jsonl / text capture for wheel 0x24 voltages and CAN2 UL/UO markers."""
    volts: dict[int, list[int]] = {1: [], 2: [], 3: [], 4: []}
    ul_esrs: dict[str, int] = {}
    uo_count = 0
    id5_nonzero = 0
    id6_nonzero = 0

    text = path.read_text(encoding="utf-8", errors="replace")
    for line in text.splitlines():
        for m in RE_WHEEL_VBUS.finditer(line):
            volts[int(m.group(1))].append(int(m.group(2), 16))
        for m in RE_UL.finditer(line):
            esr = m.group(1)
            ul_esrs[esr] = ul_esrs.get(esr, 0) + 1
        for m in RE_UO.finditer(line):
            uo_count += 1
            if int(m.group(6)) != 0:
                id5_nonzero += 1
            if int(m.group(11)) != 0:
                id6_nonzero += 1

    wheel_stats = {}
    for mid, samples in volts.items():
        if samples:
            wheel_stats[mid] = {
                "n": len(samples),
                "min_mv": min(samples),
                "med_mv": int(statistics.median(samples)),
                "max_mv": max(samples),
                "over_24500": sum(1 for v in samples if v > 24500),
                "under_20000": sum(1 for v in samples if v < 20000),
            }
    return {
        "file": str(path),
        "wheels": wheel_stats,
        "ul_esrs": ul_esrs,
        "uo_count": uo_count,
        "id5_nonzero": id5_nonzero,
        "id6_nonzero": id6_nonzero,
    }


def scan_recordings(root: Path) -> list[dict]:
    results = []
    for p in sorted(root.rglob("events.jsonl")):
        item = analyze_file(p)
        if item["wheels"] or item["ul_esrs"] or item["uo_count"]:
            results.append(item)
    return results


def format_summary(results: list[dict]) -> str:
    if not results:
        return "未在 recordings 中找到包含 0x24 电压或 UL/UO 数据的 events.jsonl。"
    lines = [f"=== 历史 recordings 纵向扫描（共 {len(results)} 个有效会话）==="]
    for item in results:
        session = Path(item["file"]).parent.name
        parts = []
        for mid in (1, 2, 3, 4):
            w = item["wheels"].get(mid)
            if w:
                flag = " [!]" if (w["over_24500"] or w["under_20000"]) else ""
                parts.append(f"ID{mid}:{w['min_mv']}/{w['med_mv']}/{w['max_mv']}mV(n={w['n']}){flag}")
        can2_str = ""
        if item["ul_esrs"] or item["uo_count"]:
            can2_str = f" | UL={item['ul_esrs']} UO={item['uo_count']}(ID5!=0:{item['id5_nonzero']},ID6!=0:{item['id6_nonzero']})"
        lines.append(f"- {session}: " + (", ".join(parts) if parts else "无0x24") + can2_str)
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="离线纵向分析 recordings 中的四轮电压与 CAN2 记录")
    parser.add_argument(
        "--root",
        default=str(Path(__file__).resolve().parents[1] / "recordings"),
        help="recordings 根目录",
    )
    args = parser.parse_args(argv)
    results = scan_recordings(Path(args.root))
    print(format_summary(results))
    return 0


if __name__ == "__main__":
    sys.exit(main())
