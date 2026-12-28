"""Cross the real C command parser, CAN2 probe, desktop decoder and Enter gate.

Only a subprocess pipe and the mocked links of test_linked_main are used.
No physical serial ports or device tools are used.
"""

import argparse
import json
import subprocess
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tests_offline"), str(ROOT / "pc_remote")]
import x42s
from mechanism_client import parse_status
from test_linked_main import linked
from verify_yaw_reversal import require, unpack


def power_path(exe, raw, expected, *, dropped=False):
    # Admission is at UINT32_MAX. Parameter readback must work across wrap.
    fixture = (str(exe), "2", "2", "0.005", "12", str(0xFFFFFFFF - 245), "vbus=" + raw)
    lines = ["0 U?", "5 UNR3C", "35 U?", "135 UNR?", "165 U?"]
    sim = subprocess.run(
        fixture,
        input="\n".join(lines) + "\n",
        check=False,
        capture_output=True,
        text=True,
        timeout=5,
    )
    require(sim.returncode == 0, (raw, sim.stderr[-120:], sim.returncode))
    rows = [unpack(x) for x in sim.stdout.splitlines()]
    require(len(rows) == 5, raw)
    for row, _ in rows:
        require(
            not any(
                (
                    row.fault,
                    row.pvfault,
                    row.portfault,
                    row.dm_fault,
                    row.power,
                    row.j,
                    row.k,
                    row.l,
                    row.vm,
                    row.session,
                    row.timeout,
                )
            ),
            (raw, row),
        )
    initial, admitted, waiting, result, after = [r[1] for r in rows]
    require(admitted == "UNR,ok=1,valid=0,reg=60,raw=00000000,at=4294967295", admitted)
    require(result == "UNR,ok=1,valid=1,reg=60,raw=" + raw + ",at=1", result)
    require(
        parse_status(initial)["vp"] == 1
        and parse_status(waiting)["busy"] == 1
        and not parse_status(after)["busy"],
        (initial, waiting, after),
    )
    # Keep the motors disabled to exercise the cold pre-enable path. A
    # successful case ends on the first four virtual F3 packets before motion.
    with linked("07", False) as ctx:
        app, _panel, bridge, _, clock, _, writes, advance = ctx
        bridge._record = lambda *_: None
        bridge._reply_cv = threading.Condition()
        bridge._replies = []

        def receive(line):
            x42s.SlcanBridge._handle_line(bridge, line)

        def status(line, dt):
            s = parse_status(line)
            advance(
                dt,
                on=False,
                vp=s["vp"],
                sr=s["sr"],
                busy=s["busy"],
                js=s["js"],
                zw=s["zw"],
            )

        def enables():
            return [mid for mid, payload in bridge.frames if payload[0] == 0xF3]

        status(initial, 0.04)
        app.toggle_arm()
        require("UNR3C\r" in writes and not enables(), (raw, writes))
        clock.advance(0.005)
        receive(admitted)
        status(waiting, 0.03)
        status(waiting, 0.095)
        require("UNR?\r" in writes and not enables(), (raw, writes))
        clock.advance(0.005)
        if not dropped:
            receive(result)
        status(after, 0.03)
        require(not enables(), (raw, "enabled without post-read idle status"))
        for _ in range(18 if dropped else 2):
            status(after, 0.05)
        require(
            not app.armed
            and not any(
                cmd.startswith(("UR", "UV", "UB", "UQ0", "UE")) for cmd in writes
            ),
            (raw, writes),
        )
        ids = sorted(enables())
        require(
            ids == ([1, 2, 3, 4] if expected else []), (raw, ids, app.unlock.message)
        )
        if not expected:
            require(
                not app.unlock.pending and app.unlock.supply_notice,
                (raw, app.unlock.phase),
            )
        if raw == "419E1A80":
            require(
                "19.763" in app.unlock.supply_notice
                and "20.000" in app.unlock.supply_notice,
                app.unlock.supply_notice,
            )
        return {
            "raw": raw,
            "lost_readback": dropped,
            "virtual_enables": ids,
            "notice": app.unlock.supply_notice,
        }


def run(exe):
    records = [
        power_path(exe, raw, ok)
        for raw, ok in (
            ("419E1A80", False),
            ("419FFFFF", False),
            ("41A00000", True),
            ("41C00000", True),
            ("41E00000", True),
            ("41E00001", False),
            ("7FC00000", False),
            ("00000000", False),
        )
    ]
    records.append(power_path(exe, "41C00000", False, dropped=True))
    return records


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("fixture", type=Path)
    p.add_argument("--report", type=Path)
    args = p.parse_args()
    observations = run(args.fixture.resolve(strict=True))
    if args.report:
        args.report.write_text(
            json.dumps(observations, ensure_ascii=False, indent=2) + "\n",
            encoding="utf8",
        )
    print(
        "PASS 9 virtual voltage paths: register, rollover, desktop guard, loss, no motion"
    )
