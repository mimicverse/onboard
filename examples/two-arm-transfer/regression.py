# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Contact and release regression tests. No external controller is involved."""

import json
from concurrent.futures import ProcessPoolExecutor

from transfer import Transfer


def run(args):
    side, pause, mode = args
    env = Transfer(side, friction=0.008 if mode == "slip" else 1.0)
    source, target = ("d", "a") if side == 1 else ("a", "d")
    pickup = "wwww" + source * 3 + "f"
    travel = target * 6
    sequence = {
        "normal": pickup + "eee" + travel + "qqqr",
        "slip": pickup + "eee" + travel + "qqqr",
        "push": pickup + travel + "r",
        "drop": pickup + "eee" + travel + "r",
        "hold": pickup + "eee" + travel + "qqq",
        "return": pickup + "eeeqqqr",
        "correct": pickup + "eee" + target * 3 + source + target * 4 + "qqqr",
    }[mode]
    for key in sequence:
        env.move(key)
        env.advance(pause)
    env.advance(800)
    return {
        "mode": mode,
        "parcel_side": "right" if side > 0 else "left",
        "pause_ms": pause,
        "delivered": env.delivered,
        "peak_mm": round(1000 * env.peak, 2),
        "carry_mm": round(1000 * env.carry, 2),
        "bilateral_ms": env.bilateral_ms,
        "settled_ms": env.rest,
        "inside": env.inside,
        "expected": mode in {"normal", "correct"},
    }


if __name__ == "__main__":
    jobs = [(s, p, "normal") for s in (1, -1) for p in [0, 400, 1900]]
    jobs += [
        (s, 100, m)
        for s in (1, -1)
        for m in ["hold", "push", "drop", "return", "slip", "correct"]
    ]
    with ProcessPoolExecutor(4) as pool:
        results = list(pool.map(run, jobs))
    print(json.dumps(results, indent=2))
    failures = [row for row in results if row["expected"] != row["delivered"]]
    if failures:
        raise SystemExit(f"Unexpected transfer results: {failures}")
