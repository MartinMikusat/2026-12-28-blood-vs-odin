#!/usr/bin/env python3
"""Run the 8-variant x 15-core-mode showdown and compare against data/w130-bench.csv.

Uses /usr/bin/time -l on Apple Silicon macOS (do not wrap in `timeout`).
Exits non-zero if any run fails or any hash differs across variants.
"""

import argparse
import csv
import re
import subprocess
import sys
from pathlib import Path

BINS = [
    ("LLVM-safe", "./build/f_llvm_safe"),
    ("LLVM-nb-lto", "./build/f_llvm_nb_lto"),
    ("ASG-safe", "./build/f_asg_safe"),
    ("ASG-nb-lto", "./build/f_asg_nb_lto"),
    ("ASG-nb-pgolto", "./build/f_asg_nb_pgolto"),
    ("BLOOD-safe", "./build/f_blood_safe"),
    ("BLOOD-opt3lto", "./build/f_blood_opt3lto"),
    ("BLOOD-pgolto", "./build/f_blood_pgolto"),
]

SU = "models/Su_Laegildah_Low.stl"
BE = "models/benchy.stl"

MODES = [
    ("T2-FUSED-8T", ["--stl", SU, "--fused", "--threads", "8", "--iters", "5"]),
    ("T3-E32-1T", ["--stl", SU, "--e32", "--threads", "1", "--iters", "5"]),
    ("T3-E32-8T", ["--stl", SU, "--e32", "--threads", "8", "--iters", "5"]),
    ("T4a-GCODE-1T", ["--stl", SU, "--gcode", "--threads", "1", "--iters", "3"]),
    ("T4a-GCODE-8T", ["--stl", SU, "--gcode", "--threads", "8", "--iters", "3"]),
    ("T4b-DIRECT-8T", ["--stl", SU, "--direct", "--threads", "8", "--iters", "5"]),
    ("T4d-TPPAR-HASH", ["--stl", SU, "--tp-par", "--threads", "8", "--iters", "5"]),
    ("T4d-TPPAR-NOHASH-SU", ["--stl", SU, "--tp-par", "--no-hash", "--threads", "8", "--iters", "5"]),
    ("T4d-TPPAR-NOHASH-BE", ["--stl", BE, "--tp-par", "--no-hash", "--threads", "8", "--iters", "10"]),
    ("T4c-SIMP-RDP-GCODE", ["--stl", SU, "--simplify", "--simp-algo", "0", "--gcode", "--threads", "8", "--iters", "3"]),
    ("T4c-SIMP-VW-GCODE", ["--stl", SU, "--simplify", "--simp-algo", "1", "--gcode", "--threads", "8", "--iters", "3"]),
    ("T4c-SIMP-RDP-TPPAR-NH", ["--stl", SU, "--simplify", "--simp-algo", "0", "--tp-par", "--no-hash", "--threads", "8", "--iters", "5"]),
    ("T4c-SIMP-VW-TPPAR-NH", ["--stl", SU, "--simplify", "--simp-algo", "1", "--tp-par", "--no-hash", "--threads", "8", "--iters", "5"]),
    ("T5-M3-BENCH-200", ["--m3-bench", "--iters", "200"]),
    ("T5-M3-REAL-BE-20", ["--stl", BE, "--m3-real", "--iters", "20"]),
]

HASH_KEYS = {
    "geom_hash", "reg_hash", "wall_hash", "infill_hash", "gcode_hash", "tp_hash",
    "bool_hash", "vatti_hash", "topo_hash", "layers", "regions", "holes",
    "wall_segs", "infill_segs", "gcode_bytes", "gcode_cmds", "tp_moves", "print_time_us", "ok",
}

RE_INS = re.compile(r"^\s*(\d+)\s+instructions retired", re.M)
RE_CYC = re.compile(r"^\s*(\d+)\s+cycles elapsed", re.M)
RE_RSS = re.compile(r"^\s*(\d+)\s+maximum resident set size", re.M)
RE_TOT = re.compile(r"total_us=([0-9.]+)")


def signature(text: str) -> str:
    lines = [l for l in text.splitlines() if re.match(r"^(e32|gcode|fused|m3_bench|m3_real) ", l)]
    if not lines:
        return ""
    return " ".join(sorted(p for p in lines[-1].split() if "=" in p and p.split("=", 1)[0] in HASH_KEYS))


def family_counts(counts: dict[str, int]) -> dict[str, int]:
    fam = {"LLVM": 0, "ASG": 0, "BLOOD": 0}
    for name, n in counts.items():
        if name.startswith("LLVM"):
            fam["LLVM"] += n
        elif name.startswith("ASG"):
            fam["ASG"] += n
        elif name.startswith("BLOOD"):
            fam["BLOOD"] += n
    return fam


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the 8-variant x 15-core-mode showdown.")
    parser.add_argument("--ref", default="data/w130-bench.csv", help="Reference CSV path")
    parser.add_argument("--out", default="", help="Optional output CSV path")
    parser.add_argument("--no-pgo", action="store_true", help="Skip PGO variants (6 variants)")
    parser.add_argument("--mode", action="append", default=[], help="Run only named mode(s)")
    args = parser.parse_args()

    bins = [b for b in BINS if not (args.no_pgo and "pgolto" in b[0])]
    missing = [path for _, path in bins if not Path(path).is_file()]
    if missing:
        print("Missing built binaries:", ", ".join(missing), file=sys.stderr)
        return 1

    modes = [m for m in MODES if not args.mode or m[0] in args.mode]
    if not modes:
        print("No matching modes selected.", file=sys.stderr)
        return 1

    ref = {}
    ref_path = Path(args.ref)
    if ref_path.is_file():
        with ref_path.open() as f:
            for r in csv.DictReader(f):
                ref[(r["mode"], r["build"])] = r

    rows = []
    run_fails = 0
    parity_fails = 0

    for mname, margs in modes:
        ref_sig = None
        for bname, bpath in bins:
            p = subprocess.run(["/usr/bin/time", "-l", bpath] + margs, capture_output=True, text=True)
            if p.returncode != 0:
                print(f"RUN_FAIL {mname} {bname}: rc={p.returncode}", file=sys.stderr)
                run_fails += 1
                continue
            sig = signature(p.stdout)
            if not sig:
                print(f"NO_HASH {mname} {bname}", file=sys.stderr)
                parity_fails += 1
            elif ref_sig is None:
                ref_sig = sig
            elif sig != ref_sig:
                print(f"PARITY_FAIL {mname} {bname}\n  REF: {ref_sig}\n  GOT: {sig}", file=sys.stderr)
                parity_fails += 1

            mi = RE_INS.search(p.stderr)
            mc = RE_CYC.search(p.stderr)
            mr = RE_RSS.search(p.stderr)
            mt = RE_TOT.search(p.stdout)
            ins = int(mi.group(1)) if mi else 0
            cyc = int(mc.group(1)) if mc else 0
            rss = round(int(mr.group(1)) / (1024 * 1024)) if mr else 0
            tot = float(mt.group(1)) if mt else None
            rows.append((mname, bname, ins, cyc, rss, tot))

    print(f"SHOWDOWN_PARITY runs={len(rows)} run_fails={run_fails} parity_fails={parity_fails}")

    if ref:
        max_ins = (0.0, "", "")
        max_cyc = (0.0, "", "")
        for m, b, ins, cyc, rss, _ in rows:
            r = ref.get((m, b))
            if not r or not ins or not cyc:
                continue
            di = (ins - int(r["instructions"])) / int(r["instructions"]) * 100
            dc = (cyc - int(r["cycles"])) / int(r["cycles"]) * 100
            if abs(di) > abs(max_ins[0]):
                max_ins = (di, m, b)
            if abs(dc) > abs(max_cyc[0]):
                max_cyc = (dc, m, b)
        print(f"max |ins delta| vs {args.ref}: {max_ins[0]:+.2f}% ({max_ins[1]} {max_ins[2]})")
        print(f"max |cyc delta| vs {args.ref}: {max_cyc[0]:+.2f}% ({max_cyc[1]} {max_cyc[2]})")

    ins_wins: dict[str, int] = {}
    cyc_wins: dict[str, int] = {}
    rss_wins: dict[str, int] = {}
    for mname, _ in modes:
        mrows = [r for r in rows if r[0] == mname and r[2] > 0]
        if not mrows:
            continue
        iw = min(mrows, key=lambda r: r[2])[1]
        cw = min(mrows, key=lambda r: r[3])[1]
        rw = min(mrows, key=lambda r: r[4])[1]
        ins_wins[iw] = ins_wins.get(iw, 0) + 1
        cyc_wins[cw] = cyc_wins.get(cw, 0) + 1
        rss_wins[rw] = rss_wins.get(rw, 0) + 1

    print(f"WINNER_COUNTS ({len(modes)} modes):")
    print("  INS:", family_counts(ins_wins), ins_wins)
    print("  CYC:", family_counts(cyc_wins), cyc_wins)
    print("  RSS:", family_counts(rss_wins), rss_wins)

    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["mode", "build", "instructions", "cycles", "rss_mib", "total_us"])
            for m, b, ins, cyc, rss, tot in rows:
                w.writerow([m, b, ins, cyc, rss, f"{tot:.3f}" if tot is not None else ""])
        print(f"Wrote {out_path}")

    return 1 if (run_fails or parity_fails) else 0


if __name__ == "__main__":
    raise SystemExit(main())
