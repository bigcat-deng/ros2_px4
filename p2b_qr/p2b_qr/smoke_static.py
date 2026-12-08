#!/usr/bin/env python3
"""Offline smoke: decode ground_qr_target_0N PNGs → target_0N."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from p2b_qr.decode import decode_path, detect_path


def default_roots() -> List[Path]:
    here = Path(__file__).resolve()
    repo = here.parents[2]  # .../ros2_px4
    return [
        repo / "new_models" / "venue_map" / "gz_models",
        repo / "new_models" / "overlay" / "Tools" / "simulation" / "gz" / "models",
        Path.home() / "venue_map" / "gz_models",
    ]


def find_png(target: str, roots: List[Path]) -> Optional[Path]:
    name = f"{target}.png"
    for root in roots:
        cand = root / f"ground_qr_{target}" / name
        if cand.is_file():
            return cand
    return None


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--models-root",
        action="append",
        default=[],
        help="Extra gz_models root (repeatable)",
    )
    ap.add_argument("--json", action="store_true", help="Print one JSON object")
    args = ap.parse_args(argv)

    roots = [Path(p) for p in args.models_root] + default_roots()
    results = []
    ok = 0
    for i in range(1, 7):
        tid = f"target_{i:02d}"
        path = find_png(tid, roots)
        if path is None:
            results.append({"target_id": tid, "ok": False, "error": "png_missing"})
            print(f"FAIL {tid}: png not found under {roots[0]}", file=sys.stderr)
            continue
        dets = detect_path(str(path))
        hit = decode_path(str(path))
        detected = len(dets) > 0 and dets[0].corners_px is not None
        good = hit is not None and hit.payload == tid and detected
        if good:
            ok += 1
            if not args.json:
                print(f"PASS {tid} detect+decode <- {path}")
        else:
            got = hit.payload if hit else None
            print(
                f"FAIL {tid}: detected={detected} decoded={got!r} path={path}",
                file=sys.stderr,
            )
        results.append(
            {
                "target_id": tid,
                "ok": good,
                "detected": detected,
                "path": str(path),
                "decoded": hit.payload if hit else None,
                "corners_px": [list(p) for p in dets[0].corners_px] if dets else None,
                "confidence": hit.confidence if hit else 0.0,
            }
        )

    summary = {"pass": ok, "total": 6, "results": results}
    if args.json:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        print(f"smoke_static_qr: {ok}/6")
    return 0 if ok == 6 else 1


if __name__ == "__main__":
    raise SystemExit(main())
