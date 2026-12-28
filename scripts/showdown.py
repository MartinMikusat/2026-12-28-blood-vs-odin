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

REQUIRED = {
    "fused": {"snap_hash", "topo_hash", "max_err_bits", "layers"},
    "e32": {"geom_hash", "layers", "topo_paths"},
    "gcode": {"geom_hash", "reg_hash", "wall_hash", "infill_hash", "gcode_hash",
              "tp_hash", "rb_rc", "tp_moves", "print_time_us", "gcode_bytes"},
    "m3_bench": {"bool_hash", "vatti_hash"},
    "m3_real": {"bool_hash", "vatti_hash", "mismatches"},
}

RE_INS = re.compile(r"^\s*(\d+)\s+instructions retired", re.M)
RE_CYC = re.compile(r"^\s*(\d+)\s+cycles elapsed", re.M)
RE_RSS = re.compile(r"^\s*(\d+)\s+maximum resident set size", re.M)
RE_TOT = re.compile(r"total_us=([0-9.]+)")


def signature(text, args):
    kind = next((k for k in REQUIRED if "--" + k.replace("_", "-") in args), "gcode")
    lines = [line for line in text.splitlines() if line.startswith(kind + " ")]
    if len(lines) != 1:
        return ""
    fields = dict(p.split("=", 1) for p in lines[0].split() if "=" in p)
    required = REQUIRED[kind]
    if "--simplify" in args:
        required = required | {"simp_paths", "simp_rb"}
    if not all(fields.get(key) for key in required):
        return ""
    if any(fields.get(k, "0") != "0" for k in ("rb_rc", "mismatches")):
        return ""
    # Include deterministic output fields, including print_time_us (simulated time).
    return " ".join(sorted(f"{k}={v}" for k, v in fields.items()
                           if k != "fixture" and (k == "print_time_us" or not k.endswith("_us"))))


def winners(rows, index):
    low = min(row[index] for row in rows)
    families = {row[1].split("-")[0] for row in rows if row[index] == low}
    return next(iter(families)) if len(families) == 1 else "tie"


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
    if set(args.mode) - {m[0] for m in modes}:
        print("Unknown mode requested.", file=sys.stderr)
        return 1

    ref = {}
    ref_path = Path(args.ref)
    if ref_path.is_file():
        with ref_path.open() as f:
            for r in csv.DictReader(f):
                ref[(r["mode"], r["build"])] = r

    for mode, _ in modes:
        for build, _ in bins:
            record = ref.get((mode, build))
            if not record or any(int(record.get(k) or 0) <= 0 for k in ("instructions", "cycles")):
                print(f"Missing reference data for {mode} {build}", file=sys.stderr)
                return 1
    if args.out and Path(args.out).resolve() == ref_path.resolve():
        parser.error("Choose an output path different from the reference CSV")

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
            sig = signature(p.stdout, margs)
            if not sig:
                print(f"INVALID_RESULT {mname} {bname}", file=sys.stderr)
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
            if min(ins, cyc, rss) <= 0 or (mname.startswith("T4") and not tot):
                print(f"MISSING_METRIC {mname} {bname}", file=sys.stderr)
                run_fails += 1
                continue
            rows.append((mname, bname, ins, cyc, rss, tot))

    print(f"SHOWDOWN_PARITY runs={len(rows)} run_fails={run_fails} parity_fails={parity_fails}")

    if run_fails or parity_fails:
        return 1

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

    print(f"WINNER_COUNTS ({len(modes)} modes, outright family wins):")
    for i, label in enumerate(("INS", "CYC", "RSS", "TOTAL_US"), 2):
        counts = dict.fromkeys(("LLVM", "ASG", "BLOOD", "tie"), 0)
        for mode, _ in modes:
            group = [r for r in rows if r[0] == mode and r[i] is not None]
            if group:
                counts[winners(group, i)] += 1
        print(f"  {label}:", counts)

    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["mode", "build", "instructions", "cycles", "rss_mib", "total_us"])
            for m, b, ins, cyc, rss, tot in rows:
                w.writerow([m, b, ins, cyc, rss, f"{tot:.3f}" if tot is not None else ""])
        print(f"Wrote {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
