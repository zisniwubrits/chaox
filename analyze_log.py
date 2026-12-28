#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""chaox 串口日志分析工具。

用法:
    python analyze_log.py                           # 自动分析 build/tmp/ 下最新的 serial-*.log
    python analyze_log.py <log_path>                # 分析指定日志文件
    python analyze_log.py --run 3                   # 只看第 3 轮的摘要
    python analyze_log.py --run 3 --state T2_PENT_LOOP  # 打印第 3 轮指定状态的原始日志
    python analyze_log.py --lines 255:290           # 打印指定行号区间（1-indexed，闭区间）
"""

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
LOG_DIR = ROOT / "build" / "tmp"
LOG_RE = re.compile(
    r"\[LOG (\d+)\]\s+st=(\S+)\s+mode=(\S+)\s+trk=(\S+)\s+yaw=([-\d.]+)\s+d=([-\d.]+)"
)


def _setup_console():
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def find_latest_log():
    logs = sorted(LOG_DIR.glob("serial-*.log"), key=lambda p: p.stat().st_mtime, reverse=True)
    return logs[0] if logs else None


def parse_runs(lines):
    """将日志按 [SW1] START 或非 INIT_CALIB 后的 [MIS] INIT 切分为多轮。"""
    runs = []
    cur_run = None
    cur_st = None
    st_start = None
    last_rec = None

    def flush_state():
        nonlocal cur_st, st_start, last_rec
        if cur_run is not None and cur_st is not None and last_rec is not None:
            cur_run["states"].append(
                {
                    "state": cur_st,
                    "start_line": st_start[0],
                    "end_line": last_rec[0],
                    "dt_ms": last_rec[1] - st_start[1],
                    "yaw_start": st_start[4],
                    "yaw_end": last_rec[4],
                    "dist_end": last_rec[5],
                    "end_trk": last_rec[3],
                }
            )
        cur_st = st_start = last_rec = None

    for idx, raw in enumerate(lines, 1):
        s = raw.strip()
        if "[SW1] START" in s or ("[MIS] INIT" in s and cur_st is not None and cur_st != "INIT_CALIB"):
            flush_state()
            cur_run = {"index": len(runs) + 1, "start_line": idx, "header": s, "states": [], "msgs": [], "raw": []}
            runs.append(cur_run)
            continue

        if cur_run is None:
            continue

        cur_run["raw"].append((idx, s))
        m = LOG_RE.search(s)
        if m:
            t, st, mode, trk, yaw, d = (
                int(m.group(1)),
                m.group(2),
                m.group(3),
                m.group(4),
                m.group(5),
                m.group(6),
            )
            if st != cur_st:
                flush_state()
                cur_st = st
                st_start = (idx, t, mode, trk, yaw, d)
            last_rec = (idx, t, mode, trk, yaw, d)
        elif "[LOG " not in s and s:
            cur_run["msgs"].append((idx, s))

    flush_state()
    return runs


def print_summary(runs, run_filter=None):
    for run in runs:
        if run_filter is not None and run["index"] != run_filter:
            continue
        print(f"\n=== RUN {run['index']} (L{run['start_line']}: {run['header']}) ===")
        for idx, msg in run["msgs"]:
            if "[MIS] INIT" in msg or "T5_M1_SEEN" in msg or "[SW1] STOP" in msg or "FAULT" in msg:
                print(f"  [MSG L{idx:4d}] {msg}")
        for st in run["states"]:
            print(
                f"  {st['state']:20s} L{st['start_line']:4d}-L{st['end_line']:4d} "
                f"dt={st['dt_ms']:5d}ms yaw={st['yaw_start']:>6s}->{st['yaw_end']:>6s} "
                f"d={st['dist_end']:>5s} end_trk={st['end_trk']}"
            )


def print_state_detail(runs, run_idx, state_name):
    for run in runs:
        if run_idx is not None and run["index"] != run_idx:
            continue
        print(f"\n=== RUN {run['index']} | state={state_name} ===")
        for idx, text in run["raw"]:
            if f"st={state_name}" in text or "[MIS]" in text or "[SW1]" in text:
                print(f"L{idx:4d}: {text}")


def main():
    _setup_console()
    parser = argparse.ArgumentParser(description="chaox 串口日志分析工具")
    parser.add_argument("log", nargs="?", help="日志文件路径（默认取 build/tmp/ 最新 serial-*.log）")
    parser.add_argument("--run", type=int, help="只查看第 N 轮")
    parser.add_argument("--state", help="打印指定状态（如 T2_TURN_BRANCH）的原始日志")
    parser.add_argument("--lines", help="打印指定行号区间 start:end（1-indexed）")
    args = parser.parse_args()

    path = Path(args.log) if args.log else find_latest_log()
    if path is None or not path.is_file():
        sys.stderr.write("[错误] 未找到可用的串口日志文件。\n")
        return 1

    print(f"LOG: {path} ({path.stat().st_size} B)")
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()

    if args.lines:
        a, b = (int(x) for x in args.lines.split(":", 1))
        for idx in range(max(1, a), min(len(lines), b) + 1):
            print(f"L{idx:4d}: {lines[idx - 1]}")
        return 0

    runs = parse_runs(lines)
    if args.state:
        print_state_detail(runs, args.run, args.state)
    else:
        print_summary(runs, args.run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
